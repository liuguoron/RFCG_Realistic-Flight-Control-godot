extends SceneTree

## Phase 2C-04 — ActuatorCommandFrame lifecycle tests.
##
## The frame exists to make five specific bugs impossible:
##   * executing a frame that was never validated,
##   * executing a frame one tick late,
##   * reading a channel nobody wrote as "command 0",
##   * letting a second consumer apply the same frame,
##   * leaking last frame's values into a reused frame.
##
##   & $godot --headless --fixed-fps 60 --path <proj> \
##       -s res://tests/vehicle_framework/control/verify_actuator_frame.gd

var _checks: int = 0
var _fails: int = 0


func _initialize() -> void:
	_test_setup_and_begin()
	_test_writes_require_populated()
	_test_unwritten_is_not_zero()
	_test_unknown_and_nan()
	_test_validate_and_invalid_channel()
	_test_dispatch_is_tick_bound()
	_test_consume_rules()
	_test_reuse_does_not_leak()
	_test_begin_twice_refused()
	_test_discard_resets()
	_finish()


func _make_frame(ids: Array[StringName]) -> ActuatorCommandFrame:
	var frame := ActuatorCommandFrame.new()
	frame.setup(ids)
	return frame


func _ids() -> Array[StringName]:
	return [VehicleCapabilities.CH_COLLECTIVE, VehicleCapabilities.CH_CYCLIC_PITCH]


func _test_setup_and_begin() -> void:
	var frame := _make_frame(_ids())
	_check("FRAME_SETUP_CHANNEL_COUNT", frame.channel_count() == 2,
			"count=%d" % frame.channel_count())
	_check("FRAME_SETUP_STATE_CREATED",
			frame.state == ActuatorCommandFrame.State.CREATED,
			frame.state_name())
	var begun: bool = frame.begin(1, 100, 1.0 / 60.0, &"test")
	_check("FRAME_BEGIN_OK", begun and frame.state == ActuatorCommandFrame.State.POPULATED,
			"%s tick=%d" % [frame.state_name(), frame.physics_tick])
	_check("FRAME_BEGIN_STAMPS_TICK_AND_STEP",
			frame.physics_tick == 100 and is_equal_approx(frame.delta, 1.0 / 60.0),
			"tick=%d delta=%.6f" % [frame.physics_tick, frame.delta])


func _test_writes_require_populated() -> void:
	var frame := _make_frame(_ids())
	var wrote: bool = frame.set_target(VehicleCapabilities.CH_COLLECTIVE, 0.5,
			VehicleControlDemand.Validity.AVAILABLE)
	_check("FRAME_WRITE_REFUSED_BEFORE_BEGIN", not wrote and not frame.has_channel(&"nope"),
			"accepted=%s" % wrote)


func _test_unwritten_is_not_zero() -> void:
	var frame := _make_frame(_ids())
	frame.begin(1, 1, 1.0 / 60.0)
	frame.set_target(VehicleCapabilities.CH_COLLECTIVE, 0.7,
			VehicleControlDemand.Validity.AVAILABLE)
	var missing: Array[StringName] = frame.missing_channels()
	_check("FRAME_UNWRITTEN_CHANNEL_REPORTED",
			missing.size() == 1 and missing[0] == VehicleCapabilities.CH_CYCLIC_PITCH,
			"missing=%s" % str(missing))
	_check("FRAME_UNWRITTEN_IS_UNAVAILABLE_NOT_ZERO",
			frame.validity_of(VehicleCapabilities.CH_CYCLIC_PITCH)
					== VehicleControlDemand.Validity.UNAVAILABLE,
			"validity=%s" % VehicleControlDemand.validity_name(
					frame.validity_of(VehicleCapabilities.CH_CYCLIC_PITCH)))
	_check("FRAME_WRITTEN_VALUE_READS_BACK",
			is_equal_approx(frame.get_target(VehicleCapabilities.CH_COLLECTIVE), 0.7)
			and frame.is_available(VehicleCapabilities.CH_COLLECTIVE),
			"value=%.4f" % frame.get_target(VehicleCapabilities.CH_COLLECTIVE))


func _test_unknown_and_nan() -> void:
	var frame := _make_frame(_ids())
	frame.begin(1, 1, 1.0 / 60.0)
	var unknown: bool = frame.set_target(&"channel.teleport", 1.0,
			VehicleControlDemand.Validity.AVAILABLE)
	_check("FRAME_UNKNOWN_CHANNEL_REFUSED", not unknown, "accepted=%s" % unknown)
	var nan_written: bool = frame.set_target(VehicleCapabilities.CH_CYCLIC_PITCH, NAN,
			VehicleControlDemand.Validity.AVAILABLE)
	_check("FRAME_NAN_REJECTED_AND_FLAGGED",
			not nan_written
			and frame.validity_of(VehicleCapabilities.CH_CYCLIC_PITCH)
					== VehicleControlDemand.Validity.INVALID,
			"written=%s validity=%s" % [nan_written, VehicleControlDemand.validity_name(
					frame.validity_of(VehicleCapabilities.CH_CYCLIC_PITCH))])


func _test_validate_and_invalid_channel() -> void:
	var frame := _make_frame(_ids())
	frame.begin(1, 1, 1.0 / 60.0)
	frame.set_target(VehicleCapabilities.CH_COLLECTIVE, 0.5,
			VehicleControlDemand.Validity.AVAILABLE)
	frame.set_target(VehicleCapabilities.CH_CYCLIC_PITCH, 0.1,
			VehicleControlDemand.Validity.INVALID)
	var ok: bool = frame.validate()
	_check("FRAME_VALIDATE_REPORTS_INVALID",
			not ok
			and frame.rejected_channels.size() == 1
			and frame.rejected_channels[0] == VehicleCapabilities.CH_CYCLIC_PITCH,
			"ok=%s rejected=%s" % [ok, str(frame.rejected_channels)])
	_check("FRAME_VALIDATE_MOVES_STATE",
			frame.state == ActuatorCommandFrame.State.VALIDATED, frame.state_name())

	var clean := _make_frame(_ids())
	clean.begin(2, 2, 1.0 / 60.0)
	clean.set_target(VehicleCapabilities.CH_COLLECTIVE, 0.5,
			VehicleControlDemand.Validity.AVAILABLE)
	_check("FRAME_VALIDATE_CLEAN_TRUE", clean.validate()
			and clean.rejected_channels.is_empty(),
			"rejected=%s" % str(clean.rejected_channels))


func _test_dispatch_is_tick_bound() -> void:
	var frame := _make_frame(_ids())
	frame.begin(1, 500, 1.0 / 60.0)
	frame.set_target(VehicleCapabilities.CH_COLLECTIVE, 0.5,
			VehicleControlDemand.Validity.AVAILABLE)
	frame.validate()
	var stale: bool = frame.dispatch(501)
	_check("FRAME_DISPATCH_STALE_REFUSED",
			not stale and frame.state == ActuatorCommandFrame.State.VALIDATED,
			"dispatched=%s state=%s" % [stale, frame.state_name()])
	var fresh: bool = frame.dispatch(500)
	_check("FRAME_DISPATCH_SAME_TICK_OK",
			fresh and frame.state == ActuatorCommandFrame.State.DISPATCHED,
			"dispatched=%s state=%s" % [fresh, frame.state_name()])
	_check("FRAME_STALE_QUERY", not frame.is_stale(500) and frame.is_stale(501),
			"tick=%d" % frame.physics_tick)


func _test_consume_rules() -> void:
	var frame := _make_frame(_ids())
	frame.begin(1, 10, 1.0 / 60.0)
	frame.set_target(VehicleCapabilities.CH_COLLECTIVE, 0.5,
			VehicleControlDemand.Validity.AVAILABLE)
	frame.validate()
	var before_dispatch: bool = frame.consume(&"main_rotor", 10)
	_check("FRAME_CONSUME_BEFORE_DISPATCH_REFUSED", not before_dispatch,
			"accepted=%s" % before_dispatch)
	frame.dispatch(10)
	var first: bool = frame.consume(&"main_rotor", 10)
	var second: bool = frame.consume(&"main_rotor", 10)
	_check("FRAME_CONSUME_ONCE_PER_CONSUMER", first and not second,
			"first=%s second=%s consumers=%s" % [first, second, str(frame.consumed_by())])
	var other: bool = frame.consume(&"tail_rotor", 10)
	_check("FRAME_OTHER_CONSUMER_ALLOWED", other,
			"consumers=%s" % str(frame.consumed_by()))
	var late: bool = frame.consume(&"late_consumer", 11)
	_check("FRAME_CONSUME_LATE_REFUSED", not late, "accepted=%s" % late)


func _test_reuse_does_not_leak() -> void:
	var frame := _make_frame(_ids())
	frame.begin(1, 20, 1.0 / 60.0)
	frame.set_target(VehicleCapabilities.CH_COLLECTIVE, 0.9,
			VehicleControlDemand.Validity.AVAILABLE)
	frame.set_target(VehicleCapabilities.CH_CYCLIC_PITCH, 0.3,
			VehicleControlDemand.Validity.AVAILABLE)
	frame.validate()
	frame.dispatch(20)
	frame.consume(&"main_rotor", 20)
	frame.discard()
	frame.begin(2, 21, 1.0 / 60.0)
	_check("FRAME_REUSE_CLEARS_VALUES",
			is_equal_approx(frame.get_target(VehicleCapabilities.CH_COLLECTIVE), 0.0)
			and frame.missing_channels().size() == 2,
			"missing=%s" % str(frame.missing_channels()))
	_check("FRAME_REUSE_CLEARS_CONSUMERS", frame.consumed_by().is_empty(),
			"consumers=%s" % str(frame.consumed_by()))


func _test_begin_twice_refused() -> void:
	var frame := _make_frame(_ids())
	frame.begin(1, 30, 1.0 / 60.0)
	var refused: bool = frame.begin(2, 31, 1.0 / 60.0)
	_check("FRAME_BEGIN_TWICE_REFUSED",
			not refused and frame.frame_id == 1 and frame.physics_tick == 30,
			"refused=%s frame=%d tick=%d" % [refused, frame.frame_id, frame.physics_tick])


func _test_discard_resets() -> void:
	var frame := _make_frame(_ids())
	frame.begin(1, 40, 1.0 / 60.0)
	frame.set_target(VehicleCapabilities.CH_COLLECTIVE, 0.6,
			VehicleControlDemand.Validity.AVAILABLE)
	frame.discard()
	_check("FRAME_DISCARD_STATE",
			frame.state == ActuatorCommandFrame.State.DISCARDED, frame.state_name())
	_check("FRAME_DISCARD_CLEARS_VALUES",
			not frame.is_available(VehicleCapabilities.CH_COLLECTIVE)
			and frame.missing_channels().size() == 2,
			"missing=%s" % str(frame.missing_channels()))


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if not condition:
		_fails += 1
	print("FRAME %s %s -> %s" % [name, detail, "PASS" if condition else "FAIL"])


func _finish() -> void:
	print("FRAME_SUMMARY checks=%d fails=%d -> %s" % [
		_checks, _fails, "PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
