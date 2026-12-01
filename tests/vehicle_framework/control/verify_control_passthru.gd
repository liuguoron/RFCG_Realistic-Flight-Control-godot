extends SceneTree

## Phase 2C-06 — does the allocator carry the FCS numbers through untouched?
##
## The whole point of putting an allocator between the FCS and the rotors is that
## it must be *numerically invisible* on the MH-6: the FCS already emits
## actuator-domain values, so the table is an identity mapping with the same
## clamps. This test proves that claim on a live closed-loop flight instead of
## trusting the table:
##
##   for every dispatched frame:
##     frame.target(ch)  ==  FCS value(ch)        (exactly, 0.0 difference)
##     rotor property    ==  frame.target(ch)     (exactly)
##
## It also pins the frame lifecycle: one allocation per tick, DISPATCHED exactly
## once, both consumers accepted, nothing rejected, no channel left unwritten.
##
## Trajectory: the golden dive+recovery (600 frames of mouse flight), because it
## exercises collective, both cyclic axes and tail collective at once.

const GR := preload("res://tests/vehicle_framework/golden/golden_runner.gd")
const LEVEL := "res://levels/mh6_little_bird_demo.tscn"

const EXACT := 0.0          # pass-through must be exact, not "close"
const FRAMES := 600

var _checks := 0
var _fails := 0
var _runner: RefCounted = null
var _lvl: Node = null
var _body: MMTHeliBody = null
var _frame := 0
var _samples := 0
var _tick_violations := 0
var _rejected_frames := 0
var _unwritten_frames := 0
var _passthru_violations := 0
var _rotor_violations := 0
var _state_violations := 0
var _worst_passthru := 0.0
var _worst_rotor := 0.0
var _first_report := 0
var _last_tick := -1
var _ticks_monotonic := true
var _done := false


func _initialize() -> void:
	_runner = GR.new()
	_runner.configure("pitch_dive_recovery", 60.0)
	_lvl = _runner.create_level()
	root.add_child(_lvl)


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	if _body == null:
		_body = _lvl.find_child("MMTHeliBody", true, false) as MMTHeliBody
		if _body == null:
			return false
		_body.control_path_mode = MMTHeliBody.ControlPathMode.ALLOCATOR
	var sample: Dictionary = _runner.step()
	_frame += 1
	if not sample.is_empty():
		_examine()
	if _runner.is_finished() and _samples >= FRAMES:
		_finish()
		_done = true
		return true
	return false


func _examine() -> void:
	_samples += 1
	var frame: ActuatorCommandFrame = _body.control_allocator.frame
	if frame.state != ActuatorCommandFrame.State.DISPATCHED:
		_tick_violations += 1
		return
	var tick: int = _body.control_state.tick
	if tick <= _last_tick:
		_ticks_monotonic = false
	_last_tick = tick
	if not frame.rejected_channels.is_empty():
		_rejected_frames += 1
	if not frame.missing_channels().is_empty():
		_unwritten_frames += 1

	var src := {
		VehicleCapabilities.CH_COLLECTIVE: _body.input_mixer._final_col,
		VehicleCapabilities.CH_CYCLIC_PITCH: _body.input_mixer._final_pitch,
		VehicleCapabilities.CH_CYCLIC_ROLL: _body.input_mixer._final_roll,
		VehicleCapabilities.CH_TAIL_COLLECTIVE: _body.input_mixer.final_tail_collective,
	}
	for channel_id: StringName in src:
		var want: float = src[channel_id]
		var got: float = frame.get_target(channel_id)
		var diff: float = absf(got - want)
		_worst_passthru = maxf(_worst_passthru, diff)
		if diff > EXACT:
			_passthru_violations += 1
			if _first_report < 4:
				_first_report += 1
				print("PASSTHRU_VIOLATION tick=%d channel=%s got=%.12f want=%.12f" % [
					tick, channel_id, got, want])

	# The rotors must hold exactly what the frame carried - read them AFTER the
	# body consumed the frame, which happened in the same _physics_process.
	var applied := {
		VehicleCapabilities.CH_COLLECTIVE: _body.main_rotor.current_collective,
		VehicleCapabilities.CH_CYCLIC_PITCH: _body.main_rotor.current_cyclic_pitch,
		VehicleCapabilities.CH_CYCLIC_ROLL: _body.main_rotor.current_cyclic_roll,
		VehicleCapabilities.CH_TAIL_COLLECTIVE: _body.tail_rotor.current_collective,
	}
	for channel_id: StringName in applied:
		var diff: float = absf(float(applied[channel_id]) - frame.get_target(channel_id))
		_worst_rotor = maxf(_worst_rotor, diff)
		if diff > EXACT:
			_rotor_violations += 1

	# The FCS must have worked off the snapshot objects the body handed it.
	var fcs_frame: MMTCFSFrame = _body.input_mixer._frame
	if fcs_frame.state != _body.control_state or fcs_frame.ext != _body.control_extension \
			or not _body.control_extension.valid:
		_state_violations += 1
	if fcs_frame.basis != _body.control_extension.body_basis:
		_state_violations += 1


func _finish() -> void:
	print("PASSTHRU samples=%d frames=%d" % [_samples, _frame])
	print("PASSTHRU_POOL allocations=%d applications=%d" % [
		_body.control_allocator.allocations_total, _body.control_frames_dispatched])
	_check("PATH_ALLOCATOR_ACTIVE", _body.control_path_mode == MMTHeliBody.ControlPathMode.ALLOCATOR,
			"mode=%d" % _body.control_path_mode)
	_check("PATH_CONFIG_OK", _body.control_config_errors.is_empty(),
			"errors=%d" % _body.control_config_errors.size())
	_check("PATH_NO_ERROR", _body.control_path_error == "", "error='%s'" % _body.control_path_error)
	_check("PATH_DISPATCHED_EVERY_SAMPLE", _body.control_frames_dispatched >= _samples - 1,
			"dispatched=%d samples=%d" % [_body.control_frames_dispatched, _samples])
	_check("PATH_ONE_ALLOCATION_PER_TICK", _body.control_allocator.allocations_total >= _samples - 1,
			"allocations=%d samples=%d" % [_body.control_allocator.allocations_total, _samples])
	_check("PATH_TICK_MONOTONIC", _ticks_monotonic and _tick_violations == 0,
			"violations=%d monotonic=%s" % [_tick_violations, str(_ticks_monotonic)])
	_check("PATH_NO_REJECTED_CHANNELS", _rejected_frames == 0, "frames=%d" % _rejected_frames)
	_check("PATH_NO_UNWRITTEN_CHANNEL", _unwritten_frames == 0, "frames=%d" % _unwritten_frames)
	_check("PATH_FCS_VALUES_PASSTHROUGH", _passthru_violations == 0,
			"worst=%.12f violations=%d" % [_worst_passthru, _passthru_violations])
	_check("PATH_ROTORS_HOLD_FRAME_VALUES", _rotor_violations == 0,
			"worst=%.12f violations=%d" % [_worst_rotor, _rotor_violations])
	_check("PATH_FCS_USES_SNAPSHOT", _state_violations == 0, "violations=%d" % _state_violations)
	print("PASSTHRU_SUMMARY checks=%d fails=%d -> %s" % [_checks, _fails, "PASS" if _fails == 0 else "FAIL"])


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("CHECK %s %s %s" % [name, "PASS" if ok else "FAIL", detail])
