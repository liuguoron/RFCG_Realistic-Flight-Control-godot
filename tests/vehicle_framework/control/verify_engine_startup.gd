extends SceneTree
## Phase 2C closeout - engine start / stop / freewheel regression.
##
## The freewheel condition was widened from `RUNNING` to `RUNNING or STARTING`
## before Phase 2C (it belongs to the camera/startup work that is already in the
## working tree). This test is the evidence the closeout asks for:
##
##   * the start ramp is monotonic (no 0 -> 6000 -> 0 -> 6000 re-spool),
##   * the clutch locks while STARTING and carries the rotor with it,
##   * shutdown is monotonic and releases the clutch,
##   * the Phase 2C control path keeps dispatching frames through both transients.
##
##   --headless --fixed-fps 60 --path . -s res://tests/vehicle_framework/control/verify_engine_startup.gd

const START_POS := Vector3(10.56204, 400.0, 16.764647)
const STARTUP_LIMIT := 600
const SHUTDOWN_LIMIT := 400

var _lvl: Node = null
var _body: MMTHeliBody = null
var _input: MMTHeliInputState = null

var _frame := 0
var _stage := 0
var _stage_start := 0
var _done := false

var _checks := 0
var _fails := 0

var _last_rpm := 0.0
var _worst_dip := 0.0
var _start_frames := 0
var _reached_running := false
var _clutch_seen_during_start := false
var _rotor_followed := false
var _dispatched_during_start := 0
var _start_error := ""
var _start_peak := 0.0
var _stop_end_rpm := 0.0

var _shutdown_start_rpm := 0.0
var _shutdown_worst_rise := 0.0
var _shutdown_frames := 0
var _reached_off := false
var _clutch_released := false
var _dispatched_during_stop := 0
var _stop_error := ""


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	_frame += 1
	if _body == null:
		_boot()
		return false

	_body.set_controller_input(_input)
	var in_stage: int = _frame - _stage_start
	var ts: MMTTurboshaftComponent = _body.turboshaft

	match _stage:
		0:
			# START: cold ship, ramp to RUNNING.
			if in_stage == 1:
				ts.run_state = ts.RunState.OFF
				ts.current_rpm = 0.0
				ts.engine_spool_rpm = 0.0
				ts.clutch_engaged = false
				ts.clutch_locked = false
				ts.request_start()
			_sample_start(ts)
			if ts.run_state == ts.RunState.RUNNING:
				_reached_running = true
			if _reached_running and in_stage >= 30:
				_finish_start(ts)
				_next_stage()
			if in_stage >= STARTUP_LIMIT:
				_finish_start(ts)
				_next_stage()
		1:
			# SHUTDOWN: cut fuel, ramp to OFF.
			if in_stage == 1:
				_shutdown_start_rpm = ts.current_rpm
				ts.request_stop()
			var rpm: float = ts.current_rpm
			if _shutdown_frames > 0 and rpm > _last_rpm + 1.0:
				_shutdown_worst_rise = maxf(_shutdown_worst_rise, rpm - _last_rpm)
			_last_rpm = rpm
			_shutdown_frames += 1
			if _body.control_frames_dispatched > 0 and _body.control_path_error == "":
				_dispatched_during_stop += 1
			if ts.run_state == ts.RunState.OFF:
				_reached_off = true
			if _reached_off and in_stage >= 20:
				_finish_stop(ts)
				_next_stage()
			if in_stage >= SHUTDOWN_LIMIT:
				_finish_stop(ts)
				_next_stage()
		_:
			_finish()
			_done = true
			return true
	return false


func _sample_start(ts: MMTTurboshaftComponent) -> void:
	var rpm: float = ts.current_rpm
	if _start_frames > 0 and rpm < _last_rpm - 1.0:
		_worst_dip = maxf(_worst_dip, _last_rpm - rpm)
	if rpm > _last_rpm:
		_last_rpm = rpm
	_start_frames += 1
	if ts.run_state == ts.RunState.STARTING and ts.clutch_engaged:
		_clutch_seen_during_start = true
	if _body.main_rotor.rotor_rpm >= _body.main_rotor.reference_hover_rpm * 0.9:
		_rotor_followed = true
	if _body.control_frames_dispatched > 0 and _body.control_path_error == "":
		_dispatched_during_start += 1


func _finish_start(ts: MMTTurboshaftComponent) -> void:
	_start_error = _body.control_path_error
	_start_peak = ts._rpm_command


func _finish_stop(ts: MMTTurboshaftComponent) -> void:
	_stop_error = _body.control_path_error
	_stop_end_rpm = ts.current_rpm
	_clutch_released = not ts.clutch_engaged


func _boot() -> void:
	_lvl = load("res://levels/mh6_little_bird_demo.tscn").instantiate()
	root.add_child(_lvl)
	_body = _lvl.find_child("MMTHeliBody", true, false) as MMTHeliBody
	_body.control_path_mode = MMTHeliBody.ControlPathMode.ALLOCATOR
	_body.global_position = START_POS
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.gravity_scale = 1.0
	_body.can_sleep = false
	_body.input_mixer.vertical_mode = 1
	_body.input_mixer.altitude.target_alt = 400.0
	_input = MMTHeliInputState.new()
	_body.set_controller_input(_input)
	_stage_start = _frame


func _next_stage() -> void:
	_stage += 1
	_stage_start = _frame


func _finish() -> void:
	var target: float = _body.turboshaft.target_rpm
	print("ENGINE start_frames=%d peak_rpm=%s dip=%s shutdown_frames=%d end_rpm=%s" % [
		_start_frames, String.num(_start_peak, 1), String.num(_worst_dip, 3),
		_shutdown_frames, String.num(_stop_end_rpm, 3)])
	_check("ENGINE_REACHES_RUNNING", _reached_running, "run_state=RUNNING reached")
	_check("ENGINE_START_RAMP_MONOTONIC", _worst_dip < target * 0.01,
			"worst dip=%s rpm (1%% of %s = %s)" % [
				String.num(_worst_dip, 3), String.num(target, 0), String.num(target * 0.01, 1)])
	_check("ENGINE_CLUTCH_LOCKS_WHILE_STARTING", _clutch_seen_during_start,
			"clutch_engaged while run_state=STARTING")
	_check("ENGINE_ROTOR_FOLLOWS_START", _rotor_followed,
			"main rotor reached 90% of reference during the ramp")
	_check("ENGINE_START_COMMAND_REACHES_TARGET", _start_peak >= target * 0.999,
			"rpm_command=%s target=%s" % [String.num(_start_peak, 1), String.num(target, 1)])
	_check("ENGINE_CONTROL_FRAMES_DURING_START", _dispatched_during_start > 30,
			"dispatched while starting=%d" % _dispatched_during_start)
	_check("ENGINE_START_PATH_ERROR_EMPTY", _start_error == "", "error='%s'" % _start_error)
	_check("ENGINE_REACHES_OFF", _reached_off, "run_state=OFF reached")
	_check("ENGINE_SHUTDOWN_MONOTONIC", _shutdown_worst_rise < target * 0.01,
			"worst rise=%s rpm" % String.num(_shutdown_worst_rise, 3))
	_check("ENGINE_END_RPM_ZERO", _stop_end_rpm < target * 0.01,
			"end rpm=%s" % String.num(_stop_end_rpm, 3))
	_check("ENGINE_CLUTCH_RELEASES_WHEN_STOPPED", _clutch_released, "clutch disengaged at OFF")
	_check("ENGINE_CONTROL_FRAMES_DURING_STOP", _dispatched_during_stop > 10,
			"dispatched while stopping=%d" % _dispatched_during_stop)
	_check("ENGINE_STOP_PATH_ERROR_EMPTY", _stop_error == "", "error='%s'" % _stop_error)
	print("ENGINE_SUMMARY checks=%d fails=%d -> %s" % [
		_checks, _fails, "PASS" if _fails == 0 else "FAIL"])


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("CHECK %s %s %s" % [name, "PASS" if ok else "FAIL", detail])
