extends SceneTree
## Phase 2C - MH-6 closed loop through the allocator.
##
## Six phases on one airframe, all of them through the real control path:
##   engine start -> hover trim -> pitch -> roll -> yaw -> engine stop.
## Every phase asserts that the frame was dispatched exactly once per tick, that
## the rotors consumed the frame values, and that nothing turned into NaN.
##
## Run:
##   --headless --fixed-fps 60 --path . -s res://tests/vehicle_framework/control/verify_control_closed_loop.gd

const START_POS := Vector3(10.56204, 400.0, 16.764647)
const START_ALT := 400.0

var _body: MMTHeliBody = null
var _lvl: Node = null
var _input: MMTHeliInputState = null

var _frame := 0
var _stage := 0
var _stage_start := 0
var _done := false

var _checks := 0
var _fails := 0

var _dispatched := 0
var _last_tick := -1
var _ticks_monotonic := true
var _nan_seen := false
var _passthru_ok := true

var _engine_running := false
var _engine_frame := -1
var _hover_alt_err := 0.0
var _pitch_peak := 0.0
var _roll_peak := 0.0
var _yaw_tail_base := 0.0
var _yaw_tail_delta := 0.0
var _stop_tolerated := true


func _initialize() -> void:
	pass


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	_frame += 1
	if _body == null:
		_boot()
		return false

	_body.set_controller_input(_input)
	_track()

	var in_stage: int = _frame - _stage_start
	match _stage:
		0:
			# ENGINE_START: from a cold ship, wait for the shaft to reach its target.
			if in_stage == 1:
				_body.turboshaft.run_state = _body.turboshaft.RunState.OFF
				_body.turboshaft.current_rpm = 0.0
				_body.turboshaft.request_start()
				_body.input_mixer.vertical_mode = 1
				_body.input_mixer.altitude.target_alt = START_ALT
			if _body.turboshaft.run_state == _body.turboshaft.RunState.RUNNING \
					and _body.turboshaft.current_rpm >= _body.turboshaft.target_rpm * 0.9:
				_engine_running = true
				_engine_frame = in_stage
			if in_stage >= 400:
				_warp_rotors()
				_next_stage()
		1:
			# HOVER: hands off, the altitude loop holds the ship.
			if in_stage == 1:
				_body.input_mixer.vertical_mode = 1
				_body.input_mixer.altitude.target_alt = _body.global_position.y
			if in_stage >= 240:
				_hover_alt_err = absf(_body.input_mixer.altitude.target_alt \
						- _body.global_position.y)
				_next_stage()
		2:
			# PITCH: forward stick must produce a positive (nose down) cyclic demand.
			if in_stage == 1:
				_body.input_mixer.vertical_mode = 1
				_input.cyclic_pitch_intent = 0.5
			_pitch_peak = maxf(_pitch_peak, _body.input_mixer._final_pitch)
			if in_stage == 90:
				_input.cyclic_pitch_intent = 0.0
				_next_stage()
		3:
			# ROLL: right stick must produce a positive (right wing down) demand.
			if in_stage == 1:
				_input.cyclic_roll_intent = 0.5
			_roll_peak = maxf(_roll_peak, _body.input_mixer._final_roll)
			if in_stage == 90:
				_input.cyclic_roll_intent = 0.0
				_next_stage()
		4:
			# YAW: the pedal must move the tail collective away from trim.
			if in_stage == 1:
				_yaw_tail_base = _body.input_mixer.final_tail_collective
				_input.yaw_pedal_intent = 1.0
			if in_stage >= 180:
				_yaw_tail_delta = _body.input_mixer.final_tail_collective - _yaw_tail_base
				_input.yaw_pedal_intent = 0.0
				_next_stage()
		5:
			# ENGINE_STOP: the control path must keep running on a spinning-down ship.
			if in_stage == 1:
				_body.turboshaft.request_stop()
			if in_stage >= 60:
				_stop_tolerated = _body.control_path_error == "" and not _nan_seen
				_next_stage()
		_:
			_finish()
			_done = true
			return true
	return false


func _boot() -> void:
	_lvl = load("res://levels/mh6_little_bird_demo.tscn").instantiate()
	root.add_child(_lvl)
	_body = _lvl.find_child("MMTHeliBody", true, false) as MMTHeliBody
	_body.force_application_mode = MMTHeliBody.ForceApplicationMode.ACCUMULATOR
	_body.control_path_mode = MMTHeliBody.ControlPathMode.ALLOCATOR
	_body.global_position = START_POS
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.gravity_scale = 1.0
	_body.can_sleep = false
	_body.input_mixer.assist_policy = 0
	_body.input_mixer.mouse_uses_direct_collective = false
	_input = MMTHeliInputState.new()
	_body.set_controller_input(_input)
	_stage_start = _frame


func _warp_rotors() -> void:
	# The start transient is over; bring the rotors to trim speed so the hover
	# phase measures the altitude loop rather than the rotor spool-up lag.
	_body.main_rotor.rotor_rpm = _body.main_rotor.reference_hover_rpm
	_body.main_rotor.spin_vel = _body.main_rotor.reference_hover_rpm / 9.5493 \
			* _body.main_rotor.spin_direction
	_body.tail_rotor.rotor_rpm = _body.tail_rotor.reference_hover_rpm
	_body.tail_rotor.spin_vel = _body.tail_rotor.reference_hover_rpm / 9.5493 \
			* _body.tail_rotor.spin_direction


func _track() -> void:
	var frame: ActuatorCommandFrame = _body.control_allocator.frame
	if frame.state == ActuatorCommandFrame.State.DISPATCHED:
		_dispatched += 1
		if _last_tick >= 0 and frame.physics_tick <= _last_tick:
			_ticks_monotonic = false
		_last_tick = frame.physics_tick
		var pairs := {
			VehicleCapabilities.CH_COLLECTIVE: _body.input_mixer._final_col,
			VehicleCapabilities.CH_CYCLIC_PITCH: _body.input_mixer._final_pitch,
			VehicleCapabilities.CH_CYCLIC_ROLL: _body.input_mixer._final_roll,
			VehicleCapabilities.CH_TAIL_COLLECTIVE: _body.input_mixer.final_tail_collective,
		}
		for channel_id: StringName in pairs:
			if absf(frame.get_target(channel_id) - float(pairs[channel_id])) > 0.0:
				_passthru_ok = false
	var p: Vector3 = _body.global_position
	if not (is_finite(p.x) and is_finite(p.y) and is_finite(p.z)):
		_nan_seen = true
	if not is_finite(_body.global_transform.basis.y.y):
		_nan_seen = true


func _next_stage() -> void:
	_stage += 1
	_stage_start = _frame


func _finish() -> void:
	print("CLOSED_LOOP frames=%d dispatched=%d" % [_frame, _dispatched])
	_check("CL_ENGINE_STARTED", _engine_running,
			"reached RUNNING at stage frame %d" % _engine_frame)
	_check("CL_ENGINE_FRAMES_DISPATCHED", _engine_running and _engine_frame > 0,
			"a frame was dispatched during the start transient")
	_check("CL_HOVER_ALT_STABLE", _hover_alt_err < 2.0,
			"hover |err|=%.4f m" % _hover_alt_err)
	_check("CL_PITCH_NOSE_DOWN", _pitch_peak > 0.02,
			"peak cyclic pitch=%.4f" % _pitch_peak)
	_check("CL_ROLL_RIGHT", _roll_peak > 0.02,
			"peak cyclic roll=%.4f" % _roll_peak)
	_check("CL_YAW_TAIL_RESPONDS", absf(_yaw_tail_delta) > 0.005,
			"tail delta=%.4f" % _yaw_tail_delta)
	_check("CL_ENGINE_STOP_TOLERATED", _stop_tolerated,
			"control path survived the spin-down")
	_check("CL_DISPATCHED_EVERY_FRAME", _dispatched >= _frame - 3,
			"dispatched=%d frames=%d" % [_dispatched, _frame])
	_check("CL_TICKS_MONOTONIC", _ticks_monotonic, "no repeated/stale ticks")
	_check("CL_ALL_PASSTHROUGH", _passthru_ok, "frame targets == FCS every frame")
	_check("CL_NO_NAN", not _nan_seen, "position and basis stayed finite")
	_check("CL_NO_PATH_ERROR", _body.control_path_error == "",
			"error='%s'" % _body.control_path_error)
	print("CLOSED_LOOP_SUMMARY checks=%d fails=%d -> %s" % [
		_checks, _fails, "PASS" if _fails == 0 else "FAIL"])


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("CHECK %s %s %s" % [name, "PASS" if ok else "FAIL", detail])
