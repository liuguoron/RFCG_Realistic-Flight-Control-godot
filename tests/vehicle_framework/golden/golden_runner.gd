extends RefCounted

## Shared trajectory driver for the MH-6 golden baseline (Phase 1A).
##
## Both `capture_golden.gd` (writes the reference CSVs) and `verify_golden.gd`
## (re-runs and compares) drive the aircraft through THIS file, so capture and
## verification can never drift apart: there is exactly one definition of
## "what the four trajectories are".
##
## Everything here is deterministic on purpose:
##   * fixed start pose and zero initial velocities
##   * the engine is force-started (run_state = RUNNING) then the script waits
##     for a *real* hover: flight mode ALT_HOLD, |vy| small, altitude within a
##     band AND main rotor actually spinning at reference rpm
##   * wind is off in the level, physics is fixed-rate, no wall clock is used
##     (the time column is frame / fixed_fps, never Time.get_ticks_usec)
##
## Sampling starts only after the settle conditions hold, so every run begins
## its written data from the same physical state.

const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)

## Trajectory length written per test, in SECONDS after settle. The frame count
## therefore depends on the tick rate: 10 s = 600 rows at 60 Hz.
const SAMPLE_SECONDS := 10.0

## Settle window: minimum seconds of stabilisation, and the hard give-up point.
const SETTLE_MIN_SECONDS := 2.5
const SETTLE_MAX_SECONDS := 25.0

## Input is defined in *pixels per second* so the same physical hand motion
## produces the same trajectory at every tick rate (a mouse does not move
## "per frame"). At 60 Hz this is 120 px/frame, the value the live mouse path
## was measured with.
const PUSH_PX_PER_S := 7200.0
const REVERSE_SECONDS := 40.0 / 60.0

## Input schedule per test, in SECONDS of the sample window.
## Direction matches the live mouse mapping (py > 0 = stick pushed down).
const TESTS := {
	"hover": {},
	"attitude_step": {"push": [2.0, 2.5, 0.0, 1.0]},
	"yaw_response": {"push": [2.0, 2.5, 1.0, 0.0]},
	"pitch_dive_recovery": {
		"dive": [2.0, 4.0, 0.0, 1.0],
		"reverse": [5.0, 5.0 + REVERSE_SECONDS, 0.0, -1.0],
	},
	## Player-default mouse mode: DIRECT collective, no altitude hold. The lever
	## is trimmed by a scripted pilot (see _apply_trim) because a lever parked at
	## trim sinks at ~15 m/s - flying it is a pilot action, not a controller one.
	"hover_direct": {"direct_collective": true, "trim": true},
}

## Trim pilot for the DIRECT baseline: deadband proportional on altitude error.
## This models what W/S does in the game, so the logged trace is a real DIRECT
## collective response rather than an idealised one.
const TRIM_DEADBAND_M := 0.35
const TRIM_FULL_SCALE_M := 12.0
## Fixed pilot sampling period (20 Hz) across every physics rate.
const TRIM_CONTROL_PERIOD := 0.05

var test_name := "hover"
var fixed_fps := 60.0

# Mirrors of the constants so callers can read them through `get()` (get()
# does not resolve constants).
var start_alt := START_ALT
var start_pos := START_POS

var lvl: Node
var heli: RigidBody3D
var filt: Node
var ctrl: Node
var mi: RefCounted
var main_rotor: Node
var tail_rotor: Node
var turboshaft: Node
var altctl: RefCounted

var frame := 0
var phase := 0
var phase_frame := 0
var settled_frame := -1
var done := false
var failed := false
var fail_reason := ""

## Extra per-test measurements, filled while sampling (used for the console
## summary and for the discrete-event checks in verify_golden).
var peak_pitch_deg := 0.0
var peak_pitch_rate_deg := 0.0
var min_alt := 1.0e9
var max_sink := 0.0
var peak_yaw_rate := 0.0
var reverse_first_motion_frame := -1
var _reverse_start_pitch := 0.0
var _reverse_start_t := 0.0
var sample_frames := 600
var direct_collective := false
var trim_enabled := false
var _trim_clock := 0.0


func configure(name: String, fps: float) -> void:
	test_name = name
	fixed_fps = fps
	sample_frames = int(round(SAMPLE_SECONDS * fps))
	var spec: Dictionary = TESTS.get(test_name, {})
	direct_collective = bool(spec.get("direct_collective", false))
	trim_enabled = bool(spec.get("trim", false))


func known_test() -> bool:
	return TESTS.has(test_name)


## Instantiate the level and hand it to the caller (which must add it to the
## scene tree); the aircraft is not touched yet.
func create_level() -> Node:
	var packed := load("res://levels/mh6_little_bird_demo.tscn") as PackedScene
	lvl = packed.instantiate()
	return lvl


## Advance exactly one physics frame. Returns the sample dictionary when a
## sample must be written, {} otherwise. Call `is_finished()` afterwards.
func step() -> Dictionary:
	if done or failed:
		return {}
	if heli == null:
		if lvl == null or not lvl.is_inside_tree():
			return {}
		if not _resolve_nodes():
			return {}
		_start_engine()
		phase = 1
		phase_frame = 0
		return {}

	frame += 1
	phase_frame += 1
	if trim_enabled:
		_apply_trim(1.0 / maxf(fixed_fps, 1.0))

	match phase:
		1:
			if phase_frame % 120 == 0:
				print("SETTLE f=%d alt=%.2f vy=%.2f rpm=%.1f mode=%d vmode=%s col=%.3f direct=%s" % [
					phase_frame, heli.global_position.y, heli.linear_velocity.y,
					float(main_rotor.get("rotor_rpm")) if main_rotor else -1.0,
					int(altctl.get("mode")) if altctl else -1,
					str(filt.get("_dbg_vertical_mode")), float(filt.get("_final_col")),
					str(filt.get("mouse_uses_direct_collective"))])
			if _settle_conditions_met():
				settled_frame = frame
				phase = 2
				phase_frame = 0
				peak_pitch_deg = 0.0
				peak_pitch_rate_deg = 0.0
				min_alt = 1.0e9
				peak_yaw_rate = 0.0
				max_sink = 0.0
				reverse_first_motion_frame = -1
				_reverse_start_pitch = 0.0
			elif float(phase_frame) > SETTLE_MAX_SECONDS * fixed_fps:
				failed = true
				fail_reason = "no stable hover after %.1fs (alt=%.2f mode=%d rpm=%.1f)" % [
					float(phase_frame) / fixed_fps, heli.global_position.y,
					int(altctl.get("mode")) if altctl else -1,
					float(main_rotor.get("rotor_rpm")) if main_rotor else -1.0]
				return {}
		2:
			var t := float(phase_frame - 1) / fixed_fps
			var sample := _sample(phase_frame - 1, t)
			_apply_input(t)
			_track(t, sample)
			if phase_frame >= sample_frames:
				done = true
			return sample
	return {}


func is_finished() -> bool:
	return done or failed


func _resolve_nodes() -> bool:
	heli = lvl.get_node_or_null("MMTHeliBody") as RigidBody3D
	if heli == null:
		return false
	main_rotor = heli.get("main_rotor")
	tail_rotor = heli.get("tail_rotor")
	turboshaft = heli.get("turboshaft")
	if main_rotor == null or tail_rotor == null or turboshaft == null:
		failed = true
		fail_reason = "airframe component exports are not resolved"
		return true
	filt = heli.get_node_or_null("MMT_Physics_Nodes/Drivetrain/InputFilter")
	ctrl = lvl.get_node_or_null("MMTHeliPlayerController")
	if filt == null or ctrl == null:
		failed = true
		fail_reason = "InputFilter or player controller node missing"
		return true
	altctl = filt.get("altitude")
	return true


func _start_engine() -> void:
	# Initialisation convention (written into every golden CSV header):
	#   engine RUNNING, both rotors already at reference rpm, collective held by
	#   the altitude controller at START_ALT, mouse scheme with altitude hold.
	# Pre-spinning the rotors removes the 4.3 s spool-up transient (during which
	# the aircraft free-falls ~90 m) so the baseline starts from a true hover.
	turboshaft.call("request_start")
	turboshaft.set("run_state", 2)
	turboshaft.set("current_rpm", turboshaft.get("target_rpm"))
	_spin_rotor(main_rotor)
	_spin_rotor(tail_rotor)
	heli.gravity_scale = 1.0
	heli.can_sleep = false
	heli.sleeping = false
	heli.global_position = START_POS
	heli.linear_velocity = Vector3.ZERO
	heli.angular_velocity = Vector3.ZERO
	heli.global_transform.basis = Basis.IDENTITY
	filt.set("assist_policy", 0)
	# Mouse Flight defaults to DIRECT collective, which has no altitude hold -
	# a lever parked at trim sinks steadily (measured -15 m/s). Every trajectory
	# below is defined with altitude hold engaged so "hover" means hover.
	filt.set("mouse_uses_direct_collective", direct_collective)
	if altctl:
		altctl.set("target_alt", START_ALT)
		altctl.set("has_target", true)
	# Mouse flight scheme: the two attitude trajectories are defined in mouse
	# pixels, and the keyboard scheme has no equivalent "step" input.
	ctrl.set("control_scheme", 1)
	ctrl.call("_on_scheme_changed")
	mi = ctrl.get("mouse_input")


func _spin_rotor(rotor: Node) -> void:
	var ref := float(rotor.get("reference_hover_rpm"))
	var dir := float(rotor.get("spin_direction"))
	rotor.set("spin_vel", ref / 9.5493 * dir)
	rotor.set("rotor_rpm", ref)


func _settle_conditions_met() -> bool:
	if float(phase_frame) < SETTLE_MIN_SECONDS * fixed_fps:
		return false
	if altctl == null:
		return false
	# DIRECT collective has no altitude-hold mode to wait for: the scripted pilot
	# is the altitude loop, so the same altitude/velocity envelope decides.
	if not direct_collective and int(altctl.get("mode")) != 2:
		return false
	if absf(heli.linear_velocity.y) >= 0.3:
		return false
	if absf(heli.global_position.y - START_ALT) >= 3.0:
		return false
	# "run_state == RUNNING" is not proof of lift: the rotor must be at speed.
	var ref := float(main_rotor.get("reference_hover_rpm"))
	if float(main_rotor.get("rotor_rpm")) < ref * 0.9:
		return false
	return true


## Cascaded P/P: altitude error -> vertical speed demand -> collective input.
## A pure P on altitude would be a position-to-rate controller (the lever is an
## integrator), which oscillates; damping on vy is what makes it settle.
##
## Sampled-data detail (Phase 1.1.1): the law is evaluated on a FIXED wall-clock
## period, not once per physics frame. Evaluating it per frame makes the loop
## gain scale with the physics rate, so the 30/60/120 Hz comparison would be
## measuring the test pilot instead of the aircraft. The pressed action persists
## between evaluations, and the lever itself is integrated in seconds by the
## input filter, so only the sampling cadence is fixed here.
func _apply_trim(dt: float) -> void:
	_trim_clock += dt
	if _trim_clock < TRIM_CONTROL_PERIOD:
		return
	_trim_clock = 0.0

	var err := START_ALT - heli.global_position.y
	var vy := heli.linear_velocity.y
	var vy_demand := clampf(err * 0.10, -0.8, 0.8)
	var cmd := clampf((vy_demand - vy) * 0.5, -0.5, 0.5)

	Input.action_release("collective_up")
	Input.action_release("collective_down")
	if absf(err) < TRIM_DEADBAND_M and absf(vy) < 0.05:
		return
	if cmd > 0.02:
		Input.action_press("collective_up", cmd)
	elif cmd < -0.02:
		Input.action_press("collective_down", -cmd)


func release_inputs() -> void:
	Input.action_release("collective_up")
	Input.action_release("collective_down")


func _push(px: float, py: float) -> void:
	if mi != null:
		mi.call("accumulate_pixels", Vector2(px, py))


func _apply_input(t: float) -> void:
	var spec: Dictionary = TESTS[test_name]
	for key: String in spec:
		# Not every entry of a spec is an input window ("direct_collective" and
		# "trim" are flags), so only arrays are schedules.
		var raw: Variant = spec[key]
		if not (raw is Array):
			continue
		var s: Array = raw
		if s.size() < 4:
			continue
		if t >= float(s[0]) and t < float(s[1]):
			# Unit direction x pixels-per-second, converted to this frame's delta.
			_push(float(s[2]) * PUSH_PX_PER_S / fixed_fps, float(s[3]) * PUSH_PX_PER_S / fixed_fps)


func _pitch_deg() -> float:
	return rad_to_deg(asin(clampf(-heli.global_transform.basis.z.y, -1.0, 1.0)))


func _roll_deg() -> float:
	return rad_to_deg(asin(clampf(heli.global_transform.basis.x.y, -1.0, 1.0)))


func _yaw_deg() -> float:
	var fwd := -heli.global_transform.basis.z
	return rad_to_deg(atan2(-fwd.x, -fwd.z))


func _sample(f: int, t: float) -> Dictionary:
	var pos := heli.global_position
	var lv := heli.linear_velocity
	var av := heli.angular_velocity
	var md: Dictionary = main_rotor.call("get_debug_info")
	var td: Dictionary = tail_rotor.call("get_debug_info")
	return {
		"frame": f,
		"t": t,
		"px": pos.x, "py": pos.y, "pz": pos.z,
		"vx": lv.x, "vy": lv.y, "vz": lv.z,
		"wx": av.x, "wy": av.y, "wz": av.z,
		"roll": _roll_deg(), "pitch": _pitch_deg(), "yaw": _yaw_deg(),
		"alt": pos.y, "vvy": lv.y,
		"main_rpm": float(md["rpm"]), "tail_rpm": float(td["rpm"]),
		"eng_rpm": float(turboshaft.get("current_rpm")),
		"col_cmd": float(md["collective"]), "cyc_p_cmd": float(md["cyclic_pitch"]),
		"cyc_r_cmd": float(md["cyclic_roll"]), "tail_col_cmd": float(td["collective"]),
		"tilt_x": float(md["tilt_x"]), "tilt_z": float(md["tilt_z"]),
		"alt_ctl_mode": int(altctl.get("mode")) if altctl else -1,
	}


func _track(t: float, s: Dictionary) -> void:
	var pitch: float = s["pitch"]
	# Pitch is a rotation about the body +X axis (see MMTCFSRateController:
	# pitch lives on local_ang_vel.x). Yaw lives on +Y. Do not confuse the two
	# with wz, which is roll.
	peak_pitch_rate_deg = maxf(peak_pitch_rate_deg, rad_to_deg(absf(s["wx"])))
	peak_pitch_deg = maxf(peak_pitch_deg, absf(pitch))
	min_alt = minf(min_alt, s["alt"])
	max_sink = maxf(max_sink, -float(s["vvy"]))
	peak_yaw_rate = maxf(peak_yaw_rate, absf(s["wy"]))
	if test_name == "pitch_dive_recovery":
		var rev_start: float = float(TESTS[test_name]["reverse"][0])
		if t >= rev_start and _reverse_start_pitch <= 0.0:
			_reverse_start_pitch = absf(pitch)
			_reverse_start_t = t
		elif _reverse_start_pitch > 0.0 and reverse_first_motion_frame < 0:
			if absf(pitch) < _reverse_start_pitch - 0.5:
				reverse_first_motion_frame = int(round((t - _reverse_start_t) * fixed_fps))


func summary() -> String:
	var rev := "-"
	if reverse_first_motion_frame >= 0:
		rev = str(reverse_first_motion_frame)
	match test_name:
		"hover":
			return "peak_pitch=%.2fdeg peak_pitch_rate=%.2fdeg/s min_alt=%.2f settle_frame=%d" % [
				peak_pitch_deg, peak_pitch_rate_deg, min_alt, settled_frame]
		"hover_direct":
			return "peak_pitch=%.2fdeg peak_pitch_rate=%.2fdeg/s min_alt=%.2fm max_sink=%.2fm/s settle_frame=%d" % [
				peak_pitch_deg, peak_pitch_rate_deg, min_alt, max_sink, settled_frame]
		"attitude_step":
			return "peak_pitch=%.2fdeg peak_pitch_rate=%.2fdeg/s min_alt=%.2f settle_frame=%d" % [
				peak_pitch_deg, peak_pitch_rate_deg, min_alt, settled_frame]
		"yaw_response":
			return "peak_yaw_rate=%.3frad/s peak_pitch=%.2fdeg settle_frame=%d" % [
				peak_yaw_rate, peak_pitch_deg, settled_frame]
		"pitch_dive_recovery":
			return "peak_pitch=%.2fdeg peak_pitch_rate=%.2fdeg/s min_alt=%.2f reverse_latency=%sf settle_frame=%d" % [
				peak_pitch_deg, peak_pitch_rate_deg, min_alt, rev, settled_frame]
	return "settle_frame=%d" % settled_frame


## Column order of the golden CSV. Keep capture and verify in sync via this
## single constant.
const COLUMNS := [
	"frame", "t", "px", "py", "pz", "vx", "vy", "vz", "wx", "wy", "wz",
	"roll", "pitch", "yaw", "alt", "vvy",
	"main_rpm", "tail_rpm", "eng_rpm",
	"col_cmd", "cyc_p_cmd", "cyc_r_cmd", "tail_col_cmd", "tilt_x", "tilt_z", "alt_ctl_mode",
]

## Instance mirror of COLUMNS (see start_alt).
var columns: Array = COLUMNS
