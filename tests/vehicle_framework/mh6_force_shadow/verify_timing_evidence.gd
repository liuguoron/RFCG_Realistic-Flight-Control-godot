extends SceneTree

## Phase 2B-02.1 - D1/D2/D3 timing evidence, measured rather than asserted in prose.
##
## The audit says the MH-6 has three same-field couplings; until now only the code
## said so. This test reads them out of the captured frames and proves them per
## frame over a real hover:
##
##   D1  the drag torque is consumed once (exactly one F2 record per frame)
##   D2  the FCS reads the PREVIOUS frame's `aero_drag_torque_magnitude`:
##         fcs_drag_torque_source_tick == f2_capture_tick - 1
##         drag_torque_consumed(frame t) == drag_torque(F2, frame t-1)
##   D3  the rotor rpm is rewritten twice per frame (integrator, then the
##       transmission projection), and the next frame starts from the projection:
##         spin_vel_before_integrate(t) == spin_vel_after_projection(t-1)
##         rpm_used_for_f1 == |spin_vel_after_integrate| * 9.5493
##         rpm_used_for_f2 == |spin_vel_after_integrate(t-1)| * 9.5493
##       plus the measured capture order inside the frame.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_timing_evidence.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const SAMPLE_FRAMES := 60
const RPM_PER_RAD_S := 9.5493

## One captured frame, copied out of the recorder before it is reset.
class Sample:
	var tick: int = -1
	var stage_order: String = ""
	var source_tick: int = -99999
	var consumed: float = 0.0
	var f2_tick: int = -99999
	var spin_before: float = NAN
	var spin_after: float = NAN
	var spin_projected: float = NAN
	var rpm_f1: float = 0.0
	var rpm_f2: float = 0.0
	var f2_records: int = 0
	var f2_drag_torque: float = 0.0
	var f2_pure_torque: bool = false

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _finished: bool = false
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder
var _samples: Array = []
var _perturbed: bool = false


func _initialize() -> void:
	print("TIMING_EVIDENCE godot=%s" % Engine.get_version_info()["string"])


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		_boot()
		return false
	_frame += 1
	# The recorder keeps only the frame that just finished; copy it out now.
	_snapshot()
	# In a trimmed hover the drag torque is constant, so the one-frame lag can
	# only be *seen* while it moves: step the altitude target mid-run and let the
	# collective (and therefore the drag torque) follow.
	if not _perturbed and _samples.size() >= 40:
		_perturbed = true
		_body.input_mixer.altitude.target_alt = START_ALT + 4.0
	if _samples.size() >= SAMPLE_FRAMES:
		_run_checks()
		_finished = true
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
	_body.main_rotor.rotor_rpm = _body.main_rotor.reference_hover_rpm
	_body.main_rotor.spin_vel = \
			_body.main_rotor.reference_hover_rpm / RPM_PER_RAD_S * _body.main_rotor.spin_direction
	_body.tail_rotor.rotor_rpm = _body.tail_rotor.reference_hover_rpm
	_body.tail_rotor.spin_vel = \
			_body.tail_rotor.reference_hover_rpm / RPM_PER_RAD_S * _body.tail_rotor.spin_direction
	_rec = MH6ForceShadowRecorder.new()
	_body.force_shadow = _rec
	_body.main_rotor.force_shadow = _rec
	_body.tail_rotor.force_shadow = _rec


func _snapshot() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	if frame == null or frame.tick < 0 or frame.count == 0:
		return
	var sample: Sample = Sample.new()
	sample.tick = frame.tick
	sample.stage_order = frame.stage_order
	sample.source_tick = frame.fcs_drag_torque_source_tick
	sample.consumed = frame.drag_torque_consumed
	sample.f2_tick = frame.f2_capture_tick
	sample.spin_before = frame.spin_vel_before_integrate
	sample.spin_after = frame.spin_vel_after_integrate
	sample.spin_projected = frame.spin_vel_after_projection
	sample.rpm_f1 = frame.rpm_used_for_f1
	sample.rpm_f2 = frame.rpm_used_for_f2
	var f2_count: int = 0
	for i: int in frame.count:
		var r: MH6ForceShadowTypes.Record = frame.get_record(i)
		if r.source == MH6ForceShadowTypes.Source.MAIN_ROTOR_REACTION:
			f2_count += 1
			sample.f2_drag_torque = r.aux_float("drag_torque")
			sample.f2_pure_torque = r.torque_world.length() > 0.0 and r.force_world == Vector3.ZERO
	sample.f2_records = f2_count
	_samples.append(sample)


func _run_checks() -> void:
	var order_ok: int = 0
	var d2_tick_ok: int = 0
	var d2_value_ok: int = 0
	var d2_worst: float = 0.0
	var lag_transient: int = 0
	var lag_worst: float = 0.0
	var d3_chain_ok: int = 0
	var d3_worst: float = 0.0
	var f1_rpm_ok: int = 0
	var f1_rpm_worst: float = 0.0
	var f2_rpm_ok: int = 0
	var f2_rpm_worst: float = 0.0
	var f2_single_ok: int = 0
	var f2_pure_ok: int = 0
	var pairs: int = 0
	var stages: Dictionary = {}

	for i: int in _samples.size():
		var s: Sample = _samples[i]
		if s.f2_records == 1:
			f2_single_ok += 1
		if s.f2_pure_torque:
			f2_pure_ok += 1
		if not s.stage_order.is_empty():
			stages[s.stage_order] = int(stages.get(s.stage_order, 0)) + 1
		# D3 rpm identities hold inside every frame.
		var expected_f1: float = absf(s.spin_after) * RPM_PER_RAD_S
		var f1_err: float = absf(s.rpm_f1 - expected_f1)
		f1_rpm_worst = maxf(f1_rpm_worst, f1_err)
		if f1_err <= 0.01:
			f1_rpm_ok += 1
		if i == 0:
			continue
		var prev: Sample = _samples[i - 1]
		pairs += 1
		# D2: the FCS consumed the value stamped one tick earlier...
		if s.source_tick == s.f2_tick - 1:
			d2_tick_ok += 1
		# ...and that tick is the previous frame's own F2 computation.
		var value_err: float = absf(s.consumed - prev.f2_drag_torque)
		d2_worst = maxf(d2_worst, value_err)
		if value_err <= 0.01:
			d2_value_ok += 1
		# The lag is observable only while the value moves: compare what the FCS
		# consumed against what this frame's own F2 just computed.
		var same_frame_err: float = absf(s.consumed - s.f2_drag_torque)
		lag_worst = maxf(lag_worst, same_frame_err)
		if same_frame_err > 1.0e-4:
			lag_transient += 1
		# D3: this frame's integrator starts from the previous frame's projection.
		var chain_err: float = absf(s.spin_before - prev.spin_projected)
		d3_worst = maxf(d3_worst, chain_err)
		if chain_err <= 1.0e-6:
			d3_chain_ok += 1
		# D2/D3: F2's drag torque was derived from the PREVIOUS frame's rpm.
		var expected_f2: float = absf(prev.spin_after) * RPM_PER_RAD_S
		var f2_err: float = absf(s.rpm_f2 - expected_f2)
		f2_rpm_worst = maxf(f2_rpm_worst, f2_err)
		if f2_err <= 0.01:
			f2_rpm_ok += 1

	var order_text: String = ", ".join(stages.keys())
	for key: String in stages:
		if key == "F2,F1,F3,F4":
			order_ok = int(stages[key])

	_check("D1_ONE_F2_PER_FRAME", f2_single_ok == _samples.size(),
			"%d/%d frames carry exactly one F2 record" % [f2_single_ok, _samples.size()])
	_check("D1_F2_IS_PURE_TORQUE", f2_pure_ok == _samples.size(),
			"%d/%d F2 records have force=0 and |tau|>0" % [f2_pure_ok, _samples.size()])
	_check("D2_SOURCE_TICK_IS_PREVIOUS", d2_tick_ok == pairs,
			"%d/%d pairs: source_tick == f2_tick-1" % [d2_tick_ok, pairs])
	_check("D2_CONSUMED_EQUALS_PREV_F2", d2_value_ok == pairs,
			"%d/%d pairs: drag_torque_consumed == previous F2 drag_torque (worst err %s N.m)" % [
				d2_value_ok, pairs, _fmt(d2_worst)])
	_check("D2_LAG_IS_REAL", lag_transient > 0,
			"%d/%d pairs where consumed != the frame's own F2 drag torque (worst %s N.m)" % [
				lag_transient, pairs, _fmt(lag_worst)])
	_check("D3_CAPTURE_ORDER", order_ok == _samples.size(),
			"measured stage_order=%s (%d/%d frames are F2,F1,F3,F4)" % [
				order_text, order_ok, _samples.size()])
	_check("D3_INTEGRATOR_STARTS_FROM_PROJECTION", d3_chain_ok == pairs,
			"%d/%d pairs: spin_before(t) == spin_after_projection(t-1) (worst %s rad/s)" % [
				d3_chain_ok, pairs, _fmt(d3_worst)])
	_check("D3_PROJECTION_REWRITES_SPIN", _projection_delta() > 1.0e-4,
			"|spin_after_integrate - spin_after_projection| max = %s rad/s" % \
					_fmt(_projection_delta()))
	_check("D3_F1_USES_POST_INTEGRATION_RPM", f1_rpm_ok == _samples.size(),
			"%d/%d frames: rpm_used_for_f1 == |spin_after|*9.5493 (worst %s rpm)" % [
				f1_rpm_ok, _samples.size(), _fmt(f1_rpm_worst)])
	_check("D3_F2_USES_PREVIOUS_FRAME_RPM", f2_rpm_ok == pairs,
			"%d/%d pairs: rpm_used_for_f2 == |spin_after(t-1)|*9.5493 (worst %s rpm)" % [
				f2_rpm_ok, pairs, _fmt(f2_rpm_worst)])
	print("TIMING SAMPLE tick=%d order=%s source_tick=%d f2_tick=%d consumed=%s prev_f2=%s" % [
		_samples[_samples.size() - 1].tick, _samples[_samples.size() - 1].stage_order,
		_samples[_samples.size() - 1].source_tick, _samples[_samples.size() - 1].f2_tick,
		_fmt(_samples[_samples.size() - 1].consumed),
		_fmt(_samples[_samples.size() - 2].f2_drag_torque)])
	print("TIMING SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("TIMING RESULT %s" % ("PASS" if _fails == 0 else "FAIL"))


func _projection_delta() -> float:
	var worst: float = 0.0
	for s: Sample in _samples:
		if is_nan(s.spin_after) or is_nan(s.spin_projected):
			continue
		worst = maxf(worst, absf(s.spin_after - s.spin_projected))
	return worst


## `%e` is not a valid format specifier in GDScript (`%s` of the float would print
## the full decimal), so small magnitudes go through String.num_scientific.
func _fmt(value: float) -> String:
	if is_nan(value):
		return "nan"
	if absf(value) < 1.0e-3:
		return String.num_scientific(value)
	return String.num(value, 6)


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("CHECK OK   %s  %s" % [name, detail])
	else:
		_fails += 1
		print("CHECK FAIL %s  %s" % [name, detail])
