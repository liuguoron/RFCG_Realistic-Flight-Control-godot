extends SceneTree

## Phase 2B-02 - the shadow accumulator against an independent analytic sum.
##
## The frame stores two independent computations of the same thing:
##   * the accumulator (add_force / add_contribution, leveraged torque inside)
##   * a plain per-record sum computed by the frame itself
## AC07 requires them to agree; this test checks that over a manoeuvring run,
## together with the bookkeeping that makes the numbers trustworthy (tick
## monotonic, frame cleared every step, only F1..F4 present, no gravity).
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_force_accumulator_shadow.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const SETTLE_FRAMES := 90
const MEASURE_FRAMES := 120

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _phase: int = 0
var _finished: bool = false
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder

var _max_force_err: float = 0.0
var _max_torque_err: float = 0.0
var _max_force_scale: float = 1.0
var _max_torque_scale: float = 1.0
var _count_mismatch: int = 0
var _tick_regressions: int = 0
var _last_tick: int = -1
var _frames_measured: int = 0
var _min_vertical: float = 1e9
var _max_sources: int = 0
var _weights_seen: bool = false


func _initialize() -> void:
	print("ACCUMULATOR_SHADOW godot=%s" % Engine.get_version_info()["string"])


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
				Input.action_press("pitch_fwd")
				_phase = 1
				_phase_frames = 0
		1:
			_measure()
			_phase_frames += 1
			if _phase_frames == 20:
				Input.action_release("pitch_fwd")
				Input.action_press("yaw_right")
			if _phase_frames >= MEASURE_FRAMES:
				Input.action_release("yaw_right")
				_check_all()
				_report()
	return _finished


var _phase_frames: int = 0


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


func _measure() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	_frames_measured += 1
	_max_force_err = maxf(_max_force_err,
			frame.force_sum_world.distance_to(frame.force_from_forces_world))
	_max_torque_err = maxf(_max_torque_err, frame.accumulator_torque_error())
	_max_force_scale = maxf(_max_force_scale, frame.force_sum_world.length())
	_max_torque_scale = maxf(_max_torque_scale, frame.torque_sum_world.length())
	if frame.tick <= _last_tick:
		_tick_regressions += 1
	_last_tick = frame.tick
	# Only the four audited sources may appear, and none of them is gravity:
	# a gravity record would make the vertical share collapse towards 0.
	for i: int in frame.count:
		var r: MH6ForceShadowTypes.Record = frame.get_record(i)
		if r.source < 0 or r.source >= MH6ForceShadowTypes.SOURCE_COUNT:
			_weights_seen = true
	_max_sources = maxi(_max_sources, frame.count)
	_min_vertical = minf(_min_vertical, frame.force_sum_world.y)
	# The plain sum must equal the sum of the individual records (no double
	# counting, no missed contribution).
	if frame.valid_count + frame.skipped_count + frame.rejected_count != frame.count:
		_count_mismatch += 1


func _check_all() -> void:
	_check("ACC_FRAMES_MEASURED", _frames_measured >= MEASURE_FRAMES - 2,
			"frames=%d" % _frames_measured)
	_check("ACC_FORCE_MATCHES_PLAIN_SUM",
			_max_force_err <= 1e-5 * _max_force_scale,
			"max_err=%s N on max |F|=%s" % [str(_max_force_err), str(_max_force_scale)])
	_check("ACC_TORQUE_MATCHES_PLAIN_SUM",
			_max_torque_err <= 1e-5 * maxf(_max_torque_scale, 1.0),
			"max_err=%s N.m on max |tau|=%s" % [str(_max_torque_err), str(_max_torque_scale)])
	_check("ACC_TICK_MONOTONIC", _tick_regressions == 0,
			"regressions=%d last_tick=%d" % [_tick_regressions, _last_tick])
	_check("ACC_COUNTS_CONSISTENT", _count_mismatch == 0,
			"frames_with_bad_counts=%d" % _count_mismatch)
	_check("ACC_ONLY_AUDITED_SOURCES", not _weights_seen,
			"sources outside F1..F4=%s count_max=%d" % [str(_weights_seen), _max_sources])
	# Gravity and collision are engine-level and must NOT be in the sum: the
	# vertical component stays near the rotor thrust (~12 kN), it does not drop
	# by the 11.76 kN weight.
	_check("ACC_NO_GRAVITY_IN_SUM", _min_vertical > 5000.0,
			"min force_sum.y=%.1f N (weight is 11760 N, applied by the engine)" % _min_vertical)
	_check("ACC_FRAME_NOT_ACCUMULATING_ACROSS_STEPS", _max_sources <= 4,
			"max records in one frame=%d (a leaking frame would grow without bound)" % _max_sources)
	_check("ACC_RECORDER_NO_ERRORS", _rec.last_error == "",
			"last_error='%s' frames=%d" % [_rec.last_error, _rec.frames_captured])
	print("ACC_SAMPLE f1=%.1f f2=%.1f f3=%.1f f4=%.1f sum=(%.1f, %.1f, %.1f)" % [
		_record_mag(0), _record_mag(1), _record_mag(2), _record_mag(3),
		_rec.frame.force_sum_world.x, _rec.frame.force_sum_world.y,
		_rec.frame.force_sum_world.z])


func _record_mag(source: int) -> float:
	var r: MH6ForceShadowTypes.Record = _rec.frame.find(source)
	if r == null or not r.is_valid():
		return 0.0
	return r.force_world.length() + r.torque_world.length()


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("ACC %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("ACC %s %s -> FAIL" % [name, detail])


func _report() -> void:
	print("ACC SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_FORCE_ACCUMULATOR DONE fails=%d" % _fails)
	_finished = true
	quit(0 if _fails == 0 else 1)
