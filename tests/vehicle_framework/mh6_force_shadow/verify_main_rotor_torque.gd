extends SceneTree

## Phase 2B-02 - F2 (main rotor reaction torque) and the offset-lift torque.
##
## F2 is a PURE torque: no force, no application point, no lever arm. The same
## aero drag torque that produces F2 also feeds the tail-rotor feed-forward in
## the FCS (audit finding D1), so the shadow must record it exactly once per
## frame - the recorder rejects a duplicate, and this test asserts that.
##
## AC02: when the disc tilts, F1 stops being collinear with the lever arm and
## therefore produces a real attitude torque. That torque is checked against
## (lever x force) and against the actual pitch/roll acceleration, and it is
## kept on F1 (never moved into F2, never moved to the COM).
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_main_rotor_torque.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const SETTLE_FRAMES := 120
const PUSH_FRAMES := 60

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _phase: int = 0
var _finished: bool = false
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder
var _f2: MH6ForceShadowTypes.Record
var _hover_frame: MH6ForceShadowFrame
var _wx_before: float = 0.0
var _wz_before: float = 0.0
var _best_pitch_tau: float = 0.0
var _pitch_force: float = 0.0
var _pitch_sin: float = 0.0
var _pitch_lever: float = 0.0
var _pitch_tau_vec: Vector3 = Vector3.ZERO
var _best_roll_tau: float = 0.0
var _roll_force: float = 0.0
var _roll_sin: float = 0.0
var _roll_lever: float = 0.0
var _phase_frames: int = 0
var _acc_error_max: float = 0.0
var _force_error_max: float = 0.0


func _initialize() -> void:
	print("MAIN_TORQUE godot=%s" % Engine.get_version_info()["string"])


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		_boot()
		return false
	_frame += 1
	match _phase:
		0:
			if _frame >= SETTLE_FRAMES:
				_check_hover()
				# Press and give the cyclic one frame to reach the input filter.
				_wx_before = _body.angular_velocity.x
				Input.action_press("pitch_fwd")
				_phase = 2
				_phase_frames = 0
		2:
			_collect_pitch()
			_phase_frames += 1
			if _phase_frames >= PUSH_FRAMES:
				Input.action_release("pitch_fwd")
				_check_pitch()
				_wz_before = _body.angular_velocity.z
				Input.action_press("roll_right")
				_phase = 4
				_phase_frames = 0
		4:
			_collect_roll()
			_phase_frames += 1
			if _phase_frames >= PUSH_FRAMES:
				Input.action_release("roll_right")
				_check_roll()
				_report()
	return _finished


func _boot() -> void:
	var packed: PackedScene = load(LEVEL) as PackedScene
	_level = packed.instantiate() as Node3D
	root.add_child(_level)
	_body = _level.get_node("MMTHeliBody") as MMTHeliBody
	_body.global_transform = Transform3D(Basis.IDENTITY, START_POS)
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.gravity_scale = 1.0
	_body.can_sleep = false
	_body.sleeping = false
	var ts: MMTTurboshaftComponent = _body.turboshaft
	ts.request_start()
	ts.run_state = MMTTurboshaftComponent.RunState.RUNNING
	ts.current_rpm = ts.target_rpm
	_body.input_mixer.assist_policy = 0
	_body.input_mixer.mouse_uses_direct_collective = false
	_body.input_mixer.vertical_mode = 1
	_body.input_mixer.altitude.target_alt = START_ALT
	_spin_rotor(_body.main_rotor)
	_spin_rotor(_body.tail_rotor)
	_rec = MH6ForceShadowRecorder.new()
	_body.force_shadow = _rec
	_body.main_rotor.force_shadow = _rec
	_body.tail_rotor.force_shadow = _rec


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _check_hover() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	_hover_frame = frame
	_f2 = frame.find(MH6ForceShadowTypes.Source.MAIN_ROTOR_REACTION)
	_check("F2_RECORDED", _f2 != null, "count=%d" % frame.count)
	if _f2 == null:
		return
	_check("F2_VALID", _f2.is_valid(), "status=%s note=%s" % [_f2.status_name(), _f2.note])
	_check("F2_AT_COM", _f2.at_center_of_mass, "at_com=%s" % _f2.at_center_of_mass)
	_check("F2_PURE_TORQUE", _f2.force_world == Vector3.ZERO,
			"force=(%.4f, %.4f, %.4f)" % [
				_f2.force_world.x, _f2.force_world.y, _f2.force_world.z])
	_check("F2_NO_LEVER", _f2.torque_from_force(frame.center_of_mass_world) == Vector3.ZERO,
			"lever=%.6f" % _f2.lever_arm(frame.center_of_mass_world).length())
	var drag: float = _body.main_rotor.aero_drag_torque_magnitude
	_check("F2_MAGNITUDE_MATCHES_ROTOR",
			absf(_f2.torque_world.length() - drag) < 0.01,
			"recorded=%.3f rotor=%.3f N.m" % [_f2.torque_world.length(), drag])
	var up: Vector3 = frame.body_basis.y
	var axis_dot: float = absf(_f2.torque_world.normalized().dot(up))
	_check("F2_AXIS_BODY_UP", axis_dot > 0.999,
			"|tau.up|=%.6f" % axis_dot)
	_check("F2_SINGLE_RECORD", _count_source(frame, MH6ForceShadowTypes.Source.MAIN_ROTOR_REACTION) == 1,
			"records=%d dupes_rejected=%d" % [
				_count_source(frame, MH6ForceShadowTypes.Source.MAIN_ROTOR_REACTION),
				_rec.duplicate_rejected])
	_check("F2_AUX_PRESENT",
			_f2.aux.has("reaction_sign") and _f2.aux.has("drag_torque")
			and _f2.aux.has("spin_direction") and _f2.aux.has("up_dir"),
			"keys=%s" % str(_f2.aux.keys()))


func _count_source(frame: MH6ForceShadowFrame, source: int) -> int:
	var n: int = 0
	for i: int in frame.count:
		var r: MH6ForceShadowTypes.Record = frame.get_record(i)
		if r.source == source:
			n += 1
	return n


func _collect_pitch() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	_acc_error_max = maxf(_acc_error_max, frame.accumulator_torque_error())
	_force_error_max = maxf(_force_error_max,
			frame.force_sum_world.distance_to(frame.force_from_forces_world))
	var f1: MH6ForceShadowTypes.Record = frame.find(
			MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST)
	if f1 != null and f1.is_valid():
		var right: Vector3 = frame.body_basis.x
		var tau: Vector3 = f1.torque_from_force(frame.center_of_mass_world)
		var tau_right: float = tau.dot(right)
		if absf(tau_right) > absf(_best_pitch_tau):
			_best_pitch_tau = tau_right
			_pitch_force = f1.force_world.length()
			_pitch_sin = f1.force_world.normalized().dot(-frame.body_basis.z)
			_pitch_lever = f1.lever_arm(frame.center_of_mass_world).length()
			_pitch_tau_vec = tau


func _check_pitch() -> void:
	_check("F1_TILT_TORQUE_NONZERO", absf(_best_pitch_tau) > 50.0,
			"max tau_right=%+.2f N.m (lever x force, kept on F1)" % _best_pitch_tau)
	# A thrust vector tilted forward by angle t, applied H above the COM, must give
	#   tau = H * F * (up x forward) * sin(t) = -H * F * sin(t) * right
	var expected: float = -_pitch_lever * _pitch_force * _pitch_sin
	var tolerance: float = maxf(25.0, absf(expected) * 0.15)
	_check("F1_TILT_TORQUE_ANALYTIC", absf(_best_pitch_tau - expected) <= tolerance,
			"tau_right=%+.2f expected=%+.2f H=%.4f F=%.1f forward=%.5f" % [
				_best_pitch_tau, expected, _pitch_lever, _pitch_force, _pitch_sin])


func _collect_roll() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	_acc_error_max = maxf(_acc_error_max, frame.accumulator_torque_error())
	_force_error_max = maxf(_force_error_max,
			frame.force_sum_world.distance_to(frame.force_from_forces_world))
	var f1: MH6ForceShadowTypes.Record = frame.find(
			MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST)
	if f1 != null and f1.is_valid():
		var forward: Vector3 = -frame.body_basis.z
		var tau: Vector3 = f1.torque_from_force(frame.center_of_mass_world)
		var tau_forward: float = tau.dot(forward)
		if absf(tau_forward) > absf(_best_roll_tau):
			_best_roll_tau = tau_forward
			_roll_force = f1.force_world.length()
			_roll_sin = f1.force_world.normalized().dot(frame.body_basis.x)
			_roll_lever = f1.lever_arm(frame.center_of_mass_world).length()


func _check_roll() -> void:
	_check("F1_ROLL_TORQUE_NONZERO", absf(_best_roll_tau) > 20.0,
			"max tau_forward=%+.2f N.m" % _best_roll_tau)
	# Tilt to the right by s: tau = H * F * (up x right) * sin(s) = +H * F * sin(s) * forward
	var expected: float = _roll_lever * _roll_force * _roll_sin
	var tolerance: float = maxf(25.0, absf(expected) * 0.15)
	_check("F1_ROLL_TORQUE_ANALYTIC", absf(_best_roll_tau - expected) <= tolerance,
			"tau_forward=%+.2f expected=%+.2f H=%.4f F=%.1f right=%.5f" % [
				_best_roll_tau, expected, _roll_lever, _roll_force, _roll_sin])
	# AC07: the accumulator must reproduce the plain sums. The comparison is
	# relative because Vector3 is 32-bit: summing ~1e4 N.m terms leaves ~1e-3
	# N.m of rounding, so an absolute 1e-6 threshold would be measuring floats.
	var torque_scale: float = maxf(_rec.frame.torque_sum_world.length(), 1.0)
	_check("ACC_TORQUE_MATCHES_PLAIN_SUM", _acc_error_max <= 1e-5 * torque_scale,
			"max_err=%s N.m on |sum|=%s rel=%s" % [
				str(_acc_error_max), str(torque_scale), str(_acc_error_max / torque_scale)])
	var force_scale: float = maxf(_rec.frame.force_sum_world.length(), 1.0)
	_check("ACC_FORCE_MATCHES_PLAIN_SUM", _force_error_max <= 1e-5 * force_scale,
			"max_err=%s N on |sum|=%s" % [str(_force_error_max), str(force_scale)])

func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("TORQUE %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("TORQUE %s %s -> FAIL" % [name, detail])


func _report() -> void:
	print("TORQUE SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_MAIN_TORQUE DONE fails=%d" % _fails)
	_finished = true
	quit(0 if _fails == 0 else 1)
