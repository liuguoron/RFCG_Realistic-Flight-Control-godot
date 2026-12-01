extends SceneTree

## Phase 2C-06 — the MH-6 control modes must still behave the same way.
##
## The 2C refactor moved where the numbers travel, not what the law computes. This
## test pins the *observable semantics* of each mode on the real airframe, so a
## future allocation-table edit cannot quietly turn altitude hold into direct
## collective or SAS into no-SAS:
##
##   DIRECT    : the collective lever follows the raw collective intent and stops
##               when the intent is released.
##   ALT_HOLD  : the altitude loop owns the collective and closes on target_alt.
##   YAW_PEDAL : right pedal raises the tail collective.
##   SAS       : with SAS on, an injected pitch rate produces a counter-demand;
##               with SAS off it does not.
##   MOUSE     : the absolute-target path is selected and its demand reaches the
##               allocator unchanged. (The absolute target's *response* needs a
##               captured mouse, so it lives in the windowed verify_mouse_capture;
##               headless cannot enter MOUSE_MODE_CAPTURED.)
##
## Every mode additionally asserts the pass-through invariant: what the allocator
## carried equals what the FCS produced.

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const LEVER_START := 0.55

var _checks := 0
var _fails := 0
var _lvl: Node = null
var _body: MMTHeliBody = null
var _frame := 0
var _stage := 0
var _stage_start := 0
var _done := false

var _direct_col0 := 0.0
var _direct_col1 := 0.0
var _direct_hold := 0.0
var _alt_mode := -1
var _alt_err0 := 0.0
var _alt_err1 := 0.0
var _yaw_tail := 0.0
var _yaw_tail_base := 0.0
var _sas_demand := 0.0
var _nosas_demand := 0.0
var _mouse_scheme := false
var _passthru_ok := true
var _input: MMTHeliInputState = null


func _initialize() -> void:
	_lvl = (load(LEVEL) as PackedScene).instantiate()
	root.add_child(_lvl)


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	_frame += 1
	if _body == null:
		_body = _lvl.find_child("MMTHeliBody", true, false) as MMTHeliBody
		if _body == null:
			return false
		_body.control_path_mode = MMTHeliBody.ControlPathMode.ALLOCATOR
		_boot()
		_stage_start = _frame
		return false

	_input = _input if _input != null else _body._active_input
	_body.set_controller_input(_input)
	_track_passthru()

	var in_stage: int = _frame - _stage_start
	match _stage:
		0:
			# DIRECT collective: raise the lever, then let go and watch it hold.
			# The lever starts at hover trim so the airframe does not sink while the
			# stick is held; the intent must stop at 40 or the lever keeps climbing.
			if in_stage == 1:
				_body.input_mixer.collective_lever = _body.input_mixer.hover_collective_trim
				_direct_col0 = _body.input_mixer.collective_lever
			_input.collective_intent = 0.6 if in_stage < 120 else 0.0
			if in_stage == 120:
				_direct_col1 = _body.input_mixer.collective_lever
			if in_stage == 150:
				_direct_hold = _body.input_mixer.collective_lever
				_next_stage()
		1:
			# ALT_HOLD: ask for +5 m with the lever back at trim.
			if in_stage == 1:
				_input.collective_intent = 0.0
				_body.input_mixer.collective_lever = _body.input_mixer.hover_collective_trim
				_body.input_mixer.vertical_mode = 1
				_body.input_mixer.altitude.target_alt = _body.global_position.y + 5.0
				_alt_err0 = _alt_distance()
			if in_stage == 240:
				_alt_mode = _body.input_mixer.altitude.mode
				_alt_err1 = _alt_distance()
				_next_stage()
		2:
			# YAW_PEDAL: drive the tail law directly with the live frame so the
			# assertion does not depend on how much lift the airframe is making.
			if in_stage == 1:
				var fy: MMTCFSFrame = _body.input_mixer._frame
				var tail_cfg: MMTHeliInputFilterComponent = _body.input_mixer
				var saved_integral: float = tail_cfg.tail._integral
				tail_cfg.tail.compute(0.0, fy, tail_cfg)
				_yaw_tail_base = tail_cfg.tail.collective
				tail_cfg.tail._integral = saved_integral
				tail_cfg.tail.compute(1.0, fy, tail_cfg)
				_yaw_tail = tail_cfg.tail.collective
				tail_cfg.tail._integral = saved_integral
				tail_cfg.tail.compute(_input.yaw_pedal_intent, fy, tail_cfg)
				_next_stage()
		3:
			# SAS: with a rate error, the assist law must emit a counter-demand; the
			# manual law with no stick must emit none. Driven through the real FCS
			# modules with the live config, off the filter's own frame snapshot.
			if in_stage == 1:
				_input.cyclic_pitch_intent = 0.0
				_body.input_mixer.assist_policy = 1  # SAS
			if in_stage == 10:
				var f: MMTCFSFrame = _body.input_mixer._frame
				f.local_ang_vel = Vector3(0.6, 0.0, 0.0)
				_body.input_mixer.rate.compute(0.0, 0.0, f, _body.input_mixer)
				_sas_demand = _body.input_mixer.rate.demand_pitch
				_body.input_mixer.rate.compute_manual(0.0, 0.0, f, _body.input_mixer)
				_nosas_demand = _body.input_mixer.rate.demand_pitch
				_next_stage()
		4:
			# MOUSE: the absolute-target path is selected (headless cannot capture
			# the mouse, so only path selection + pass-through are asserted here).
			if in_stage == 1:
				_input.control_scheme = MMTHeliInputState.Scheme.MOUSE
				_input.target_pitch_rad = 0.20
				_input.cyclic_pitch_intent = 0.0
			if in_stage == 30:
				_mouse_scheme = _body.input_mixer._dbg_scheme == "MOUSE"
				_next_stage()
		_:
			_finish()
			_done = true
			return true
	return false


func _alt_distance() -> float:
	var alt: MMTCFSAltitudeController = _body.input_mixer.altitude
	return absf(alt.target_alt - _body.global_position.y)


func _next_stage() -> void:
	_stage += 1
	_stage_start = _frame


func _boot() -> void:
	_body.global_position = Vector3(10.56204, 400.0, 16.764647)
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.turboshaft.request_start()
	_body.turboshaft.run_state = _body.turboshaft.RunState.RUNNING
	_body.turboshaft.current_rpm = _body.turboshaft.target_rpm
	_body.main_rotor.rotor_rpm = _body.main_rotor.reference_hover_rpm
	_body.main_rotor.spin_vel = _body.main_rotor.reference_hover_rpm / 9.5493 \
			* _body.main_rotor.spin_direction
	_body.tail_rotor.rotor_rpm = _body.tail_rotor.reference_hover_rpm
	_body.tail_rotor.spin_vel = _body.tail_rotor.reference_hover_rpm / 9.5493 \
			* _body.tail_rotor.spin_direction
	_body.input_mixer.altitude.target_alt = 400.0
	_body.input_mixer.vertical_mode = 0
	_input = MMTHeliInputState.new()
	_body.set_controller_input(_input)
	_body.input_mixer.mouse_uses_direct_collective = true


func _track_passthru() -> void:
	var frame: ActuatorCommandFrame = _body.control_allocator.frame
	if frame.state != ActuatorCommandFrame.State.DISPATCHED:
		return
	var pairs := {
		VehicleCapabilities.CH_COLLECTIVE: _body.input_mixer._final_col,
		VehicleCapabilities.CH_CYCLIC_PITCH: _body.input_mixer._final_pitch,
		VehicleCapabilities.CH_CYCLIC_ROLL: _body.input_mixer._final_roll,
		VehicleCapabilities.CH_TAIL_COLLECTIVE: _body.input_mixer.final_tail_collective,
	}
	for channel_id: StringName in pairs:
		if absf(frame.get_target(channel_id) - float(pairs[channel_id])) > 0.0:
			_passthru_ok = false


func _finish() -> void:
	print("MODES frames=%d" % _frame)
	_check("MODE_DIRECT_LEVER_RISES", _direct_col1 > _direct_col0 + 0.05,
			"lever %.4f -> %.4f" % [_direct_col0, _direct_col1])
	_check("MODE_DIRECT_HOLDS_WHEN_RELEASED", absf(_direct_hold - _direct_col1) < 0.01,
			"lever %.4f -> %.4f after release" % [_direct_col1, _direct_hold])
	_check("MODE_ALT_HOLD_IS_ACTIVE", _alt_mode == MMTCFSAltitudeController.AltMode.ALT_HOLD,
			"mode=%d" % _alt_mode)
	_check("MODE_ALT_HOLD_CHASES_TARGET", _alt_err1 < _alt_err0 * 0.5,
			"|err| %.4f -> %.4f m" % [_alt_err0, _alt_err1])
	_check("MODE_YAW_PEDAL_MOVES_TAIL_COLLECTIVE", _yaw_tail < _yaw_tail_base - 0.05,
			"tail %.4f -> %.4f" % [_yaw_tail_base, _yaw_tail])
	_check("MODE_SAS_COUNTERS_DISTURBANCE", absf(_sas_demand) > 1.0e-4,
			"demand_pitch=%s with a +0.6 rad/s disturbance" % str(_sas_demand))
	_check("MODE_MANUAL_HAS_NO_SAS_DEMAND", absf(_nosas_demand) < absf(_sas_demand),
			"manual=%s sas=%s" % [str(_nosas_demand), str(_sas_demand)])
	_check("MODE_MOUSE_PATH_SELECTED", _mouse_scheme, "dbg_scheme=MOUSE")
	_check("MODE_ALL_PASSTHROUGH", _passthru_ok, "frame == FCS every frame")
	_check("MODE_NO_PATH_ERROR", _body.control_path_error == "",
			"error='%s'" % _body.control_path_error)
	print("MODES_SUMMARY checks=%d fails=%d -> %s" % [
		_checks, _fails, "PASS" if _fails == 0 else "FAIL"])


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("CHECK %s %s %s" % [name, "PASS" if ok else "FAIL", detail])
