extends RefCounted
class_name VehicleControlAllocator

## Phase 2C-03 — Control demand -> actuator commands.
##
## The allocator is deliberately generic: it walks a VehicleControlAllocationProfile
## table and maps each control-demand channel onto one actuator channel. It knows
## nothing about rotors, helicopters, or the MH-6 mixing coefficients — those live
## in the profile Resource, which is data (Phase 0 P0-3: no hidden mixing layer).
##
## What it does:
##   * reads ONE VehicleControlDemand snapshot and ONE VehicleMotionState snapshot,
##   * maps each configured row with clamp + saturation reporting + failure policy,
##   * writes an ActuatorCommandFrame that has already been validated.
##
## What it must NOT do (Phase 2C §4.3):
##   * find nodes, read the physics body, or sample state (that is the BodyOwner),
##   * integrate actuator dynamics or rotor speeds (that stays in the actuators),
##   * run twice for the same tick (guarded: allocate() refuses a repeated tick).
##
## The actuator frame is pooled and reused, so steady-state allocation allocates
## nothing per frame.

## Configured table. Null until configure() succeeded.
var profile: VehicleControlAllocationProfile = null
var definition: VehicleDefinition = null

## Reusable output frame (one per allocator instance, one per body owner).
var frame: ActuatorCommandFrame = ActuatorCommandFrame.new()

## Diagnostics of the last allocate() call: saturated channels, rejected
## channels, and per-channel failure-policy actions. Cleared every frame.
var last_diagnostics: Array[Dictionary] = []

## Counters, for the soak/HUD evidence.
var allocations_total: int = 0
var saturated_total: int = 0
var rejected_total: int = 0
var last_allocated_tick: int = -1

## Errors from configure(); empty means the allocator is usable.
var configuration_errors: Array[Dictionary] = []
## Reason allocate() refused, empty when it produced a frame.
var last_error: String = ""

var _frame_id: int = 0
var _hold_values: Dictionary = {}


## Validates the profile (intrinsic + against the definition's provided channels)
## and builds the frame channel pool. Returns the diagnostics: empty = ready.
func configure(new_definition: VehicleDefinition,
		new_profile: VehicleControlAllocationProfile) -> Array[Dictionary]:
	configuration_errors.clear()
	definition = new_definition
	profile = new_profile
	if profile == null:
		configuration_errors.append(_diag("ALLOC_NO_PROFILE", "profile is null", &""))
		return configuration_errors

	configuration_errors.append_array(profile.validate())
	if new_definition != null:
		configuration_errors.append_array(profile.validate_for_definition(new_definition))
	if configuration_errors.is_empty():
		frame.setup(profile.channel_ids())
		_hold_values.clear()
		last_allocated_tick = -1
	return configuration_errors


func is_configured() -> bool:
	return profile != null and configuration_errors.is_empty() and frame.channel_count() > 0


## Maps the demand onto the frame's channels for `motion_state.tick`.
##
## Returns the validated frame (state VALIDATED) or null when the allocator is
## not configured / was already run for this tick. The caller dispatches it with
## `frame.dispatch(current_tick)` after checking `frame.rejected_channels`.
func allocate(demand: VehicleControlDemand, motion_state: VehicleMotionState,
		delta: float) -> ActuatorCommandFrame:
	last_error = ""
	last_diagnostics.clear()
	if not is_configured():
		last_error = "allocator is not configured (run configure() and check configuration_errors)"
		return null
	if demand == null:
		last_error = "demand is null"
		return null
	if motion_state == null:
		last_error = "motion_state is null"
		return null
	if not is_finite(delta) or delta <= 0.0:
		last_error = "delta must be a positive finite number (got %s)" % delta
		return null

	var tick: int = motion_state.tick
	if tick == last_allocated_tick:
		# Twice in one physics frame would mean two command paths exist again.
		last_error = "allocate() already ran for tick %d" % tick
		return null

	# Recycle the previous frame. The lifecycle is CREATE -> ... -> CONSUME ->
	# DISCARD; a dispatched frame that nobody discarded yet is released here so the
	# pool is reused instead of allocating a new frame every physics frame.
	if frame.state == ActuatorCommandFrame.State.DISPATCHED \
			or frame.state == ActuatorCommandFrame.State.VALIDATED:
		frame.discard()

	_frame_id += 1
	if not frame.begin(_frame_id, tick, delta, demand.source):
		last_error = "frame.begin() refused (previous frame was not discarded)"
		return null

	for row: VehicleActuatorChannelDef in profile.allocation_rows:
		if row == null:
			continue
		_map_row(row, demand)

	var valid: bool = frame.validate()
	last_allocated_tick = tick
	allocations_total += 1

	# A channel that was never written is a hole in the frame. Under REJECT that is
	# not a valid frame: "the actuator keeps its last value" must be a decision the
	# caller makes explicitly, not something that happens because a slot was left
	# empty. ZERO and HOLD write an explicit value, so they stay dispatchable.
	for missing_id in frame.missing_channels():
		var missing_row: VehicleActuatorChannelDef = profile.find_row(missing_id)
		if missing_row == null:
			continue
		if missing_row.failure_policy != VehicleActuatorChannelDef.FailurePolicy.REJECT:
			continue
		if frame.reject_channel(missing_id):
			valid = false
			last_diagnostics.append(_diag("ALLOC_FAILURE_REJECT",
					("channel '%s' is unavailable and its failure policy is REJECT"
					% missing_id), missing_id))

	if not valid:
		rejected_total += 1
		for channel_id in frame.rejected_channels:
			if _has_diag_for(channel_id):
				continue
			last_diagnostics.append(_diag("ALLOC_CHANNEL_INVALID",
					"channel '%s' was marked INVALID by its producer" % channel_id, channel_id))
	# The frame stays VALIDATED either way: the caller inspects
	# frame.rejected_channels before dispatching, so a broken frame is never
	# dispatched silently.
	return frame


func _map_row(row: VehicleActuatorChannelDef, demand: VehicleControlDemand) -> void:
	var channel_id: StringName = row.channel_id
	if row.is_mix_row():
		_map_mix_row(row, demand)
		return
	var validity: int = demand.validity_of(row.demand_channel)

	if validity == VehicleControlDemand.Validity.INVALID:
		# Broken producer value: never silently zero it, and let the frame's
		# validate() report it.
		frame.set_target(channel_id, 0.0, VehicleControlDemand.Validity.INVALID,
				false, demand.get_channel(row.demand_channel))
		last_diagnostics.append(_diag("ALLOC_DEMAND_INVALID",
				"demand '%s' is INVALID" % row.demand_channel, channel_id))
		return

	if validity != VehicleControlDemand.Validity.AVAILABLE:
		_apply_failure_policy(row, channel_id)
		return

	var raw: float = demand.get_channel(row.demand_channel)
	var clamped: float = clampf(raw, row.demand_min, row.demand_max)
	var demand_saturated: bool = not is_equal_approx(clamped, raw)
	var mapped: Array = row.map(clamped)
	if bool(mapped[1]) or demand_saturated:
		saturated_total += 1
		last_diagnostics.append(_diag("ALLOC_SATURATED",
				"demand %s = %.6f clamped to [%.3f, %.3f], output %.6f"
				% [row.demand_channel, raw, row.demand_min, row.demand_max, float(mapped[0])],
				channel_id))
	_hold_values[channel_id] = float(mapped[0])
	frame.set_target(channel_id, float(mapped[0]),
			VehicleControlDemand.Validity.AVAILABLE, bool(mapped[1]) or demand_saturated, raw)


## UNAVAILABLE / missing demand -> explicit, documented behaviour. "Keep last
## frame" is opt-in per channel (HOLD); the default REJECT never invents a value.
func _apply_failure_policy(row: VehicleActuatorChannelDef, channel_id: StringName) -> void:
	var label: String = String(row.demand_channel) if row.demand_channel != &"" else "<mix>"
	match row.failure_policy:
		VehicleActuatorChannelDef.FailurePolicy.ZERO:
			_hold_values[channel_id] = 0.0
			frame.set_target(channel_id, 0.0, VehicleControlDemand.Validity.UNAVAILABLE, false, 0.0)
			last_diagnostics.append(_diag("ALLOC_FAILURE_ZERO",
					"demand '%s' unavailable -> explicit zero" % label, channel_id))
		VehicleActuatorChannelDef.FailurePolicy.HOLD:
			var held: float = float(_hold_values.get(channel_id, 0.0))
			frame.set_target(channel_id, held, VehicleControlDemand.Validity.UNAVAILABLE, false, 0.0)
			last_diagnostics.append(_diag("ALLOC_FAILURE_HOLD",
					"demand '%s' unavailable -> holding %.6f" % [label, held],
					channel_id))
		_:
			# REJECT: leave the slot unwritten. allocate() then promotes an
			# unwritten REJECT channel to a rejected channel, so the frame cannot be
			# dispatched with a hole in it (see the missing-channel pass there).
			last_diagnostics.append(_diag("ALLOC_FAILURE_REJECT",
					"demand '%s' unavailable -> channel not commanded"
					% label, channel_id))


## KA-58 L2 — multi-input row: u = clamp(bias + Σ A_ij·d_j, min, max).
##
## Each term contributes only while its demand channel is AVAILABLE; an
## unavailable term contributes exactly 0 (never an invented value) and is
## reported. When NO term is available the row is a dead producer and follows
## `failure_policy`, exactly like a single-channel row.
func _map_mix_row(row: VehicleActuatorChannelDef, demand: VehicleControlDemand) -> void:
	var channel_id: StringName = row.channel_id
	var mapped: Array = row.map_mixed(demand)
	var used: Array = mapped[2]
	if used.is_empty():
		_apply_failure_policy(row, channel_id)
		return
	for missing: StringName in mapped[3]:
		last_diagnostics.append(_diag("ALLOC_MIX_CHANNEL_MISSING",
				"mix row '%s': term '%s' is unavailable -> contribution 0"
				% [channel_id, missing], channel_id))
	var value: float = float(mapped[0])
	var saturated: bool = bool(mapped[1])
	if saturated:
		saturated_total += 1
		last_diagnostics.append(_diag("ALLOC_SATURATED",
				"mix row '%s' raw %.6f clamped to [%.3f, %.3f] -> %.6f"
				% [channel_id, float(mapped[4]), row.output_min, row.output_max, value],
				channel_id))
	_hold_values[channel_id] = value
	frame.set_target(channel_id, value, VehicleControlDemand.Validity.AVAILABLE,
			saturated, float(mapped[4]))


func diagnostic_codes() -> Array[String]:
	var codes: Array[String] = []
	for entry in last_diagnostics:
		codes.append(String(entry.get("code", "")))
	return codes


func describe() -> String:
	var table: String = profile.describe() if profile != null else "<unconfigured>"
	return "allocator allocations=%d saturated=%d rejected=%d errors=%d | %s" % [
		allocations_total, saturated_total, rejected_total,
		configuration_errors.size(), table]


func _has_diag_for(channel_id: StringName) -> bool:
	for entry in last_diagnostics:
		if StringName(entry.get("channel_id", "")) == channel_id:
			return true
	return false


func _diag(code: String, message: String, channel_id: StringName) -> Dictionary:
	return {"severity": "WARNING", "code": code, "subject": "control_allocator",
			"channel_id": channel_id, "message": message}
