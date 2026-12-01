extends SceneTree

## Phase 5 acceptance probe: the pitch limit must be *one-sided*.
##
## Fly into the limit, keep pushing the hand outwards, then reverse and measure
## how many frames pass before the nose actually comes back. A hidden
## accumulator (target clamped downstream only) shows up as a dead zone: the
## reverse input must "pay back" every pixel that was pushed past the limit
## before the attitude reacts.
##
## One direction per process: a sustained 25 deg dive cannot be recovered
## inside the same run without the aircraft sinking out of the test window.
##
## Usage (append after the script path):
##   -- climb      nose-up limit          (default: nose-down)
##   -- attitude   legacy angle path      (default: rate path)
##   -- trace      per-sample CSV lines

const FPS := 60
const START_ALT := 400.0
const PX_PER_FRAME := 120.0
const RAMP_FRAMES := 110
const HOLD_FRAMES := 70
const REV_FRAMES: int = 40
const REVERSE_MIN_DEG := 2.0
const LATENCY_MAX: int = 20
const LIMIT_SLACK_DEG := 3.5

var _lvl: Node
var _heli: RigidBody3D
var _filt: Node
var _ctrl: Node
var _altctl: RefCounted
var _mi: RefCounted

var _frame := 0
var _stage := 0
var _stage_frame := 0
var _limit_deg := 0.0
var _dir := 1.0          # +1 = mouse pushed down (nose down), -1 = nose up
var _trace_on := false

var _peak := 0.0
var _min_alt := 9999.0
var _rev_from := 0.0
var _rev_latency := -1
var _rev_cmd := 0.0
var _rev_d15 := 0.0


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	_trace_on = args.has("trace")
	_dir = -1.0 if args.has("climb") else 1.0
	_lvl = (load("res://levels/mh6_little_bird_demo.tscn") as PackedScene).instantiate()
	root.add_child(_lvl)
	var guard := create_timer(300.0)
	guard.timeout.connect(func() -> void:
		print("PROBE TIMEOUT stage=%d" % _stage)
		quit())


func _pitch_deg() -> float:
	return rad_to_deg(asin(clampf(-_heli.global_transform.basis.z.y, -1.0, 1.0)))


func _push(py: float) -> void:
	_mi.call("accumulate_pixels", Vector2(0.0, py))


func _physics_process(_delta: float) -> bool:
	if _heli == null:
		_heli = _lvl.get_node_or_null("MMTHeliBody") as RigidBody3D
		if _heli == null:
			return false
	var ts = _heli.get("turboshaft")
	if ts and int(ts.get("run_state")) != 2:
		ts.call("request_start")
		ts.set("run_state", 2)
		_heli.gravity_scale = 1.0
		_heli.can_sleep = false
		_heli.global_position = Vector3(10.56, START_ALT, 16.76)
		_heli.linear_velocity = Vector3.ZERO
		_filt = _heli.get_node("MMT_Physics_Nodes/Drivetrain/InputFilter")
		_altctl = _filt.get("altitude")
		_altctl.set("target_alt", START_ALT)
		_altctl.set("has_target", true)
		_filt.set("assist_policy", 0)
		if OS.get_cmdline_user_args().has("attitude"):
			_filt.set("mouse_pitch_rate_mode", false)
		_ctrl = _lvl.get_node_or_null("MMTHeliPlayerController")
		_stage = 1
		return false

	_frame += 1
	_stage_frame += 1
	match _stage:
		1:  # establish a stabilised hover
			if int(_altctl.get("mode")) == 2 and absf(_heli.linear_velocity.y) < 0.3 \
					and _stage_frame > 150 and absf(_heli.global_position.y - START_ALT) < 3.0:
				_ctrl.set("control_scheme", 1)
				_ctrl.call("_on_scheme_changed")
				_mi = _ctrl.get("mouse_input")
				_limit_deg = minf(float(_filt.get("max_thrust_tilt_deg")),
					float(_filt.get("mouse_pitch_rate_limit_deg")))
				print("PROBE hover alt=%.2f dir=%s rate_mode=%s limit=%.1f output_clamp=%.1f" % [
					_heli.global_position.y, "nose_up" if _dir < 0.0 else "nose_down",
					str(_filt.get("mouse_pitch_rate_mode")), _limit_deg,
					float(_ctrl.get("mouse_pitch_limit_deg"))])
				_peak = 0.0
				_min_alt = 9999.0
				_stage = 2
				_stage_frame = 0
			elif _stage_frame > 1200:
				print("PROBE boot failed: no hover (alt=%.2f mode=%d) -> FAIL" % [
					_heli.global_position.y, int(_altctl.get("mode"))])
				quit()
		2:  # drive to the limit
			if _stage_frame <= RAMP_FRAMES:
				_push(PX_PER_FRAME * _dir)
				_peak = maxf(_peak, absf(_pitch_deg()))
				_min_alt = minf(_min_alt, _heli.global_position.y)
				_trace(2)
			else:
				print("PROBE reach pitch=%+.2f att=%+.2f fcs=%+.2f alt=%.1f" % [
					_pitch_deg(), rad_to_deg(float(_mi.get("target_pitch_rad"))),
					rad_to_deg(float(_filt.get("_dbg_target_pitch"))), _heli.global_position.y])
				_stage = 3
				_stage_frame = 0
		3:  # keep pushing outward at the limit
			if _stage_frame <= HOLD_FRAMES:
				_push(PX_PER_FRAME * _dir)
				_peak = maxf(_peak, absf(_pitch_deg()))
				_min_alt = minf(_min_alt, _heli.global_position.y)
				_trace(3)
			else:
				var ok: bool = _peak <= _limit_deg + LIMIT_SLACK_DEG and _min_alt > 5.0
				print("LIMIT_HOLD_%s peak=%.2f limit=%.1f slack=%.1f min_alt=%.1f -> %s" % [
					"UP" if _dir < 0.0 else "DOWN", _peak, _limit_deg, LIMIT_SLACK_DEG,
					_min_alt, "PASS" if ok else "FAIL"])
				_rev_from = _pitch_deg()
				_rev_latency = -1
				_stage = 4
				_stage_frame = 0
		4:  # reverse the hand and watch for the first real movement
			if _stage_frame <= REV_FRAMES:
				_push(-PX_PER_FRAME * _dir)
				if _stage_frame <= 6:
					# Did the reverse flick reach the FCS as a reverse command? The
					# mouse module low-passes its rate over 0.04 s, so judge the
					# first few frames, not just frame 1. What must never happen is
					# the command staying outward (blocked) or glued to zero.
					_rev_cmd = maxf(_rev_cmd, float(_filt.get("_dbg_pitch_limit_cmd")) * _dir)
				var moved: float = (_pitch_deg() - _rev_from) * _dir
				if _rev_latency < 0 and moved > 0.4:
					_rev_latency = _stage_frame
				if _stage_frame == 15:
					_rev_d15 = moved
			else:
				var delta: float = (_pitch_deg() - _rev_from) * _dir
				var rate_mode: bool = bool(_filt.get("mouse_pitch_rate_mode"))
				var cmd_ok: bool = (not rate_mode) or _rev_cmd > 0.15
				var ok: bool = cmd_ok and _rev_latency > 0 and _rev_latency <= LATENCY_MAX \
					and delta >= REVERSE_MIN_DEG
				print("REVERSE_OUT_%s latency=%d d15=%+.2f d%d=%+.2f rev_cmd=%+.3f -> %s" % [
					"UP" if _dir < 0.0 else "DOWN", _rev_latency, _rev_d15, REV_FRAMES, delta,
					_rev_cmd, "PASS" if ok else "FAIL"])
				print("VERIFY_PITCH DONE dir=%s mode=%s" % [
					"climb" if _dir < 0.0 else "dive",
					"rate" if bool(_filt.get("mouse_pitch_rate_mode")) else "attitude"])
				quit()
				return true
	return false


func _trace(stage: int) -> void:
	if not _trace_on or _frame % 6 != 0:
		return
	print("T,%d,%d,%.2f,%.2f,%.2f,%.2f,%.3f" % [
		_frame, stage, rad_to_deg(float(_mi.get("target_pitch_rad"))),
		rad_to_deg(float(_filt.get("_dbg_target_pitch"))),
		_pitch_deg(), _heli.global_position.y,
		float(_filt.get("_dbg_rate_cmd_pitch"))])
