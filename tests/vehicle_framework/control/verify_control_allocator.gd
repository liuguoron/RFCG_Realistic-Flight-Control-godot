extends SceneTree

## Phase 2C-03 — VehicleControlAllocator tests.
##
## Covers the contract the BodyOwner relies on: identity mapping, clamps with
## saturation reporting, explicit failure policies (never a silent zero), the
## one-allocation-per-tick guard, determinism, and configuration that names the
## offending channel instead of "Invalid configuration".
##
##   & $godot --headless --fixed-fps 60 --path <proj> \
##       -s res://tests/vehicle_framework/control/verify_control_allocator.gd

const AUTHORITY := 0.20
const TAIL_MIN := -0.4
const TAIL_MAX := 1.0

var _checks: int = 0
var _fails: int = 0


func _initialize() -> void:
	_test_configure_clean()
	_test_identity_mapping()
	_test_saturation_and_demand_clamp()
	_test_failure_policy_reject()
	_test_failure_policy_zero()
	_test_failure_policy_hold()
	_test_invalid_demand_refuses_frame()
	_test_determinism()
	_test_one_allocation_per_tick()
	_test_unconfigured()
	_test_duplicate_channel_rejected()
	_test_channel_not_provided_rejected()
	_test_tick_stamped_on_frame()
	_finish()


func _row(channel: StringName, demand_channel: StringName, gain: float,
		out_min: float, out_max: float, demand_min: float, demand_max: float,
		policy: int = VehicleActuatorChannelDef.FailurePolicy.REJECT) -> VehicleActuatorChannelDef:
	var row := VehicleActuatorChannelDef.new()
	row.channel_id = channel
	row.demand_channel = demand_channel
	row.unit = "normalized"
	row.description = "test row"
	row.gain = gain
	row.bias = 0.0
	row.output_min = out_min
	row.output_max = out_max
	row.demand_min = demand_min
	row.demand_max = demand_max
	row.failure_policy = policy
	return row


func _profile(policy_override: int = -1) -> VehicleControlAllocationProfile:
	var profile := VehicleControlAllocationProfile.new()
	profile.profile_id = &"mh6_test"
	profile.vehicle_id = &"mh6_test_vehicle"
	var rows: Array[VehicleActuatorChannelDef] = [
		_row(VehicleCapabilities.CH_COLLECTIVE, VehicleControlDemand.CH_VERTICAL,
				1.0, 0.0, 1.0, 0.0, 1.0),
		_row(VehicleCapabilities.CH_CYCLIC_PITCH, VehicleControlDemand.CH_PITCH,
				AUTHORITY, -AUTHORITY, AUTHORITY, -1.0, 1.0),
		_row(VehicleCapabilities.CH_CYCLIC_ROLL, VehicleControlDemand.CH_ROLL,
				AUTHORITY, -AUTHORITY, AUTHORITY, -1.0, 1.0),
		_row(VehicleCapabilities.CH_TAIL_COLLECTIVE, VehicleControlDemand.CH_YAW,
				1.0, TAIL_MIN, TAIL_MAX, TAIL_MIN, TAIL_MAX),
	]
	if policy_override >= 0:
		for row in rows:
			row.failure_policy = policy_override
	profile.allocation_rows = rows
	return profile


func _definition(channels: Array[StringName]) -> VehicleDefinition:
	var spec := VehicleModuleSpec.new()
	spec.module_id = &"test.rotorcraft"
	spec.provides_channels = channels
	var definition := VehicleDefinition.new()
	definition.vehicle_id = &"mh6_test_vehicle"
	definition.force_modules = [spec]
	return definition


func _motion(tick: int) -> VehicleMotionState:
	var state := VehicleMotionState.new()
	state.tick = tick
	return state


func _demand(tick: int, roll: float, pitch: float, yaw: float, vertical: float) -> VehicleControlDemand:
	var demand := VehicleControlDemand.new()
	demand.tick = tick
	demand.source = &"test"
	demand.set_channel(VehicleControlDemand.CH_ROLL, roll)
	demand.set_channel(VehicleControlDemand.CH_PITCH, pitch)
	demand.set_channel(VehicleControlDemand.CH_YAW, yaw)
	demand.set_channel(VehicleControlDemand.CH_VERTICAL, vertical)
	return demand


func _allocator(policy_override: int = -1) -> VehicleControlAllocator:
	var allocator := VehicleControlAllocator.new()
	var errors: Array[Dictionary] = allocator.configure(_definition([
		VehicleCapabilities.CH_COLLECTIVE, VehicleCapabilities.CH_CYCLIC_PITCH,
		VehicleCapabilities.CH_CYCLIC_ROLL, VehicleCapabilities.CH_TAIL_COLLECTIVE,
	]), _profile(policy_override))
	if not errors.is_empty():
		_check("ALLOC_TEST_SETUP_CLEAN", false, str(errors))
	return allocator


func _test_configure_clean() -> void:
	var allocator := _allocator()
	_check("ALLOC_CONFIGURE_CLEAN",
			allocator.is_configured() and allocator.configuration_errors.is_empty(),
			"errors=%d" % allocator.configuration_errors.size())
	_check("ALLOC_FRAME_POOLED_CHANNELS",
			allocator.frame.channel_count() == 4,
			"count=%d" % allocator.frame.channel_count())


func _test_identity_mapping() -> void:
	var allocator := _allocator()
	var frame: ActuatorCommandFrame = allocator.allocate(
			_demand(1, -0.25, 0.5, 0.3, 0.7), _motion(1), 1.0 / 60.0)
	_check("ALLOC_IDENTITY_OUTPUT_AVAILABLE",
			frame != null and frame.state == ActuatorCommandFrame.State.VALIDATED
			and frame.rejected_channels.is_empty(),
			"frame=%s" % ("null" if frame == null else frame.state_name()))
	if frame == null:
		return
	_check("ALLOC_MAP_COLLECTIVE",
			is_equal_approx(frame.get_target(VehicleCapabilities.CH_COLLECTIVE), 0.7),
			"value=%.6f" % frame.get_target(VehicleCapabilities.CH_COLLECTIVE))
	_check("ALLOC_MAP_CYCLIC_PITCH_SCALED",
			is_equal_approx(frame.get_target(VehicleCapabilities.CH_CYCLIC_PITCH), 0.5 * AUTHORITY),
			"value=%.6f expected=%.6f" % [
				frame.get_target(VehicleCapabilities.CH_CYCLIC_PITCH), 0.5 * AUTHORITY])
	_check("ALLOC_MAP_CYCLIC_ROLL_SIGN",
			is_equal_approx(frame.get_target(VehicleCapabilities.CH_CYCLIC_ROLL), -0.25 * AUTHORITY),
			"value=%.6f" % frame.get_target(VehicleCapabilities.CH_CYCLIC_ROLL))
	_check("ALLOC_MAP_TAIL_NEGATIVE_ALLOWED",
			is_equal_approx(frame.get_target(VehicleCapabilities.CH_TAIL_COLLECTIVE), 0.3),
			"value=%.6f" % frame.get_target(VehicleCapabilities.CH_TAIL_COLLECTIVE))
	_check("ALLOC_NO_SATURATION_IN_NORMAL_RANGE",
			not frame.is_saturated(VehicleCapabilities.CH_CYCLIC_PITCH),
			"saturated=%s" % frame.is_saturated(VehicleCapabilities.CH_CYCLIC_PITCH))


func _test_saturation_and_demand_clamp() -> void:
	var allocator := _allocator()
	# pitch = 2.0 is outside the declared demand range [-1, 1]: it must be
	# clamped AND the resulting channel must be flagged saturated.
	var frame: ActuatorCommandFrame = allocator.allocate(
			_demand(2, 1.0, 2.0, -0.9, 1.0), _motion(2), 1.0 / 60.0)
	_check("ALLOC_OUTPUT_CLAMPED",
			frame != null
			and is_equal_approx(frame.get_target(VehicleCapabilities.CH_CYCLIC_PITCH), AUTHORITY),
			"value=%.6f" % (0.0 if frame == null else frame.get_target(
					VehicleCapabilities.CH_CYCLIC_PITCH)))
	_check("ALLOC_OUTPUT_SATURATION_FLAGGED",
			frame != null and frame.is_saturated(VehicleCapabilities.CH_CYCLIC_PITCH),
			"saturated=%s" % (frame != null and frame.is_saturated(
					VehicleCapabilities.CH_CYCLIC_PITCH)))
	_check("ALLOC_DEMAND_RANGE_CLAMPED",
			frame != null
			and is_equal_approx(frame.get_target(VehicleCapabilities.CH_TAIL_COLLECTIVE), TAIL_MIN),
			"value=%.6f" % (0.0 if frame == null else frame.get_target(
					VehicleCapabilities.CH_TAIL_COLLECTIVE)))
	_check("ALLOC_SATURATION_DIAGNOSTIC_PRESENT",
			allocator.diagnostic_codes().has("ALLOC_SATURATED"),
			"codes=%s" % str(allocator.diagnostic_codes()))


func _test_failure_policy_reject() -> void:
	var allocator := _allocator()
	var demand := _demand(3, 0.1, 0.1, 0.1, 0.5)
	demand.mark_unavailable(VehicleControlDemand.CH_ROLL)
	var frame: ActuatorCommandFrame = allocator.allocate(demand, _motion(3), 1.0 / 60.0)
	_check("ALLOC_REJECT_LEAVES_CHANNEL_UNCOMMANDED",
			frame != null
			and frame.missing_channels().has(VehicleCapabilities.CH_CYCLIC_ROLL),
			"missing=%s" % ("null" if frame == null else str(frame.missing_channels())))
	# REJECT must refuse the frame, not hand back a frame with a hole that the
	# actuators would silently paper over by keeping their last value.
	_check("ALLOC_REJECT_FRAME_IS_REJECTED",
			frame != null
			and frame.rejected_channels.has(VehicleCapabilities.CH_CYCLIC_ROLL),
			"rejected=%s" % ("null" if frame == null else str(frame.rejected_channels)))
	_check("ALLOC_REJECT_FRAME_NOT_DISPATCHABLE",
			frame != null
			and frame.state == ActuatorCommandFrame.State.VALIDATED
			and not frame.dispatch(_motion(3).tick),
			"dispatch refused by the caller's rejected_channels check")
	_check("ALLOC_REJECT_DIAGNOSTIC_PRESENT",
			allocator.diagnostic_codes().has("ALLOC_FAILURE_REJECT"),
			"codes=%s" % str(allocator.diagnostic_codes()))


func _test_failure_policy_zero() -> void:
	var allocator := _allocator(VehicleActuatorChannelDef.FailurePolicy.ZERO)
	var demand := _demand(4, 0.1, 0.1, 0.1, 0.5)
	demand.mark_unavailable(VehicleControlDemand.CH_ROLL)
	var frame: ActuatorCommandFrame = allocator.allocate(demand, _motion(4), 1.0 / 60.0)
	_check("ALLOC_ZERO_POLICY_WRITES_EXPLICIT_ZERO",
			frame != null
			and is_equal_approx(frame.get_target(VehicleCapabilities.CH_CYCLIC_ROLL), 0.0)
			and frame.validity_of(VehicleCapabilities.CH_CYCLIC_ROLL)
					== VehicleControlDemand.Validity.UNAVAILABLE
			and not frame.missing_channels().has(VehicleCapabilities.CH_CYCLIC_ROLL),
			"target=%.3f validity=%s" % [
				0.0 if frame == null else frame.get_target(VehicleCapabilities.CH_CYCLIC_ROLL),
				"?" if frame == null else VehicleControlDemand.validity_name(
						frame.validity_of(VehicleCapabilities.CH_CYCLIC_ROLL))])
	_check("ALLOC_ZERO_POLICY_DIAGNOSTIC",
			allocator.diagnostic_codes().has("ALLOC_FAILURE_ZERO"),
			"codes=%s" % str(allocator.diagnostic_codes()))


func _test_failure_policy_hold() -> void:
	var allocator := _allocator(VehicleActuatorChannelDef.FailurePolicy.HOLD)
	allocator.allocate(_demand(5, 0.5, 0.0, 0.0, 0.5), _motion(5), 1.0 / 60.0)
	allocator.frame.discard()
	var demand := _demand(6, 0.0, 0.0, 0.0, 0.5)
	demand.mark_unavailable(VehicleControlDemand.CH_ROLL)
	var frame: ActuatorCommandFrame = allocator.allocate(demand, _motion(6), 1.0 / 60.0)
	_check("ALLOC_HOLD_REPEATS_LAST_TARGET",
			frame != null
			and is_equal_approx(frame.get_target(VehicleCapabilities.CH_CYCLIC_ROLL), 0.5 * AUTHORITY),
			"target=%.6f expected=%.6f" % [
				0.0 if frame == null else frame.get_target(VehicleCapabilities.CH_CYCLIC_ROLL),
				0.5 * AUTHORITY])
	_check("ALLOC_HOLD_MARKED_UNAVAILABLE",
			frame != null and frame.validity_of(VehicleCapabilities.CH_CYCLIC_ROLL)
					== VehicleControlDemand.Validity.UNAVAILABLE,
			"validity=%s" % ("?" if frame == null else VehicleControlDemand.validity_name(
					frame.validity_of(VehicleCapabilities.CH_CYCLIC_ROLL))))
	_check("ALLOC_HOLD_DIAGNOSTIC",
			allocator.diagnostic_codes().has("ALLOC_FAILURE_HOLD"),
			"codes=%s" % str(allocator.diagnostic_codes()))


func _test_invalid_demand_refuses_frame() -> void:
	var allocator := _allocator()
	var demand := _demand(7, 0.0, 0.0, 0.0, 0.4)
	demand.set_channel(VehicleControlDemand.CH_PITCH, NAN)
	var frame: ActuatorCommandFrame = allocator.allocate(demand, _motion(7), 1.0 / 60.0)
	_check("ALLOC_INVALID_DEMAND_REJECTED",
			frame != null
			and frame.rejected_channels.has(VehicleCapabilities.CH_CYCLIC_PITCH),
			"rejected=%s" % ("null" if frame == null else str(frame.rejected_channels)))
	_check("ALLOC_INVALID_DEMAND_DIAGNOSTIC",
			allocator.diagnostic_codes().has("ALLOC_DEMAND_INVALID"),
			"codes=%s" % str(allocator.diagnostic_codes()))


func _test_determinism() -> void:
	var a := _allocator()
	var b := _allocator()
	var fa: ActuatorCommandFrame = a.allocate(_demand(8, 0.3, -0.4, 0.2, 0.6), _motion(8), 1.0 / 60.0)
	var fb: ActuatorCommandFrame = b.allocate(_demand(8, 0.3, -0.4, 0.2, 0.6), _motion(8), 1.0 / 60.0)
	var same := true
	for channel_id in [VehicleCapabilities.CH_COLLECTIVE, VehicleCapabilities.CH_CYCLIC_PITCH,
			VehicleCapabilities.CH_CYCLIC_ROLL, VehicleCapabilities.CH_TAIL_COLLECTIVE]:
		if not is_equal_approx(fa.get_target(channel_id), fb.get_target(channel_id)):
			same = false
	_check("ALLOC_DETERMINISTIC_SAME_INPUT", same,
			"a=%s" % ("" if fa == null else fa.describe()))


func _test_one_allocation_per_tick() -> void:
	var allocator := _allocator()
	allocator.allocate(_demand(9, 0.0, 0.0, 0.0, 0.5), _motion(9), 1.0 / 60.0)
	var second: ActuatorCommandFrame = allocator.allocate(
			_demand(9, 0.0, 0.0, 0.0, 0.5), _motion(9), 1.0 / 60.0)
	_check("ALLOC_ONE_CALL_PER_TICK",
			second == null and allocator.last_error.contains("already ran for tick 9"),
			"second=%s error='%s'" % [str(second), allocator.last_error])


func _test_unconfigured() -> void:
	var allocator := VehicleControlAllocator.new()
	var refused: bool = allocator.allocate(_demand(10, 0.0, 0.0, 0.0, 0.0),
			_motion(10), 1.0 / 60.0) == null
	_check("ALLOC_UNCONFIGURED_REFUSES",
			refused and not allocator.is_configured() and not allocator.last_error.is_empty(),
			"error='%s'" % allocator.last_error)


func _test_duplicate_channel_rejected() -> void:
	var profile := _profile()
	var duplicate: VehicleActuatorChannelDef = _row(
			VehicleCapabilities.CH_COLLECTIVE, VehicleControlDemand.CH_YAW, 1.0, 0.0, 1.0, 0.0, 1.0)
	profile.allocation_rows.append(duplicate)
	var allocator := VehicleControlAllocator.new()
	var errors: Array[Dictionary] = allocator.configure(null, profile)
	var codes: Array[String] = []
	for entry in errors:
		codes.append(String(entry.get("code", "")))
	_check("ALLOC_DUPLICATE_CHANNEL_NAMED",
			codes.has("ALLOC_DUPLICATE_CHANNEL") and not allocator.is_configured(),
			"codes=%s" % str(codes))


func _test_channel_not_provided_rejected() -> void:
	var allocator := VehicleControlAllocator.new()
	var errors: Array[Dictionary] = allocator.configure(
			_definition([VehicleCapabilities.CH_COLLECTIVE]), _profile())
	var codes: Array[String] = []
	var messages: PackedStringArray = []
	for entry in errors:
		codes.append(String(entry.get("code", "")))
		messages.append(String(entry.get("message", "")))
	_check("ALLOC_CHANNEL_NOT_PROVIDED_NAMED",
			codes.has("ALLOC_CHANNEL_NOT_PROVIDED")
			and not allocator.is_configured(),
			"codes=%s" % str(codes))
	_check("ALLOC_ERROR_MESSAGE_NAMES_CHANNEL",
			"channel.cyclic_pitch" in "\n".join(messages),
			"messages=%s" % "\n".join(messages))


func _test_tick_stamped_on_frame() -> void:
	var allocator := _allocator()
	var frame: ActuatorCommandFrame = allocator.allocate(
			_demand(11, 0.0, 0.0, 0.0, 0.5), _motion(11), 1.0 / 60.0)
	_check("ALLOC_FRAME_TICK_MATCHES_STATE",
			frame != null and frame.physics_tick == 11 and not frame.is_stale(11),
			"tick=%d" % (-1 if frame == null else frame.physics_tick))


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if not condition:
		_fails += 1
	print("ALLOC %s %s -> %s" % [name, detail, "PASS" if condition else "FAIL"])


func _finish() -> void:
	print("ALLOC_SUMMARY checks=%d fails=%d -> %s" % [
		_checks, _fails, "PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
