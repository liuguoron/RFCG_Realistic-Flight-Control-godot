extends Resource
class_name VehicleControlAllocationProfile

## Phase 2C-03 — the allocation table, as data.
##
## A profile is the ONLY place where "which control demand drives which actuator
## channel, with which gain and clamp" lives. The allocator itself is generic:
## it walks this table, so no MH-6 mixing coefficient is hard-coded in framework
## code (Phase 0 P0-3 / Phase 2C §4.3).
##
## One row per actuator channel. Two rows writing the SAME channel is an error:
## "last writer wins" is exactly the hidden duplicate-allocation bug this phase
## exists to remove.

## Stable id for evidence and HUD ("mh6_default", ...).
@export var profile_id: StringName = &""

## Reference to the vehicle definition this table was authored for. Optional at
## runtime (tests build bare profiles), but a shipping profile sets it so
## validate_for_definition() can check the channels actually exist.
@export var vehicle_id: StringName = &""

@export var allocation_rows: Array[VehicleActuatorChannelDef] = []


## Intrinsic validation (no definition needed). Returns framework-style
## diagnostics with a specific code and message per problem.
func validate() -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if profile_id == &"":
		problems.append(_problem("ALLOC_MISSING_ID", "profile_id is empty"))
	if allocation_rows.is_empty():
		problems.append(_problem("ALLOC_EMPTY", "allocation_rows is empty"))
		return problems

	var seen_channels: Dictionary = {}
	for index in allocation_rows.size():
		var row: VehicleActuatorChannelDef = allocation_rows[index]
		var subject := "row[%d]" % index
		if row == null:
			problems.append(_problem("ALLOC_NULL_ROW", "%s is null" % subject))
			continue
		if row.channel_id == &"":
			problems.append(_problem("ALLOC_MISSING_CHANNEL",
					"%s has no channel_id" % subject))
		else:
			subject = "row[%d] '%s'" % [index, row.channel_id]
			if seen_channels.has(row.channel_id):
				problems.append(_problem("ALLOC_DUPLICATE_CHANNEL",
						"%s writes the same channel as row[%d] - duplicate allocation"
						% [subject, seen_channels[row.channel_id]]))
			else:
				seen_channels[row.channel_id] = index

		if row.is_mix_row():
			_validate_mix_row(row, subject, problems)
		elif VehicleControlDemand.channel_index(row.demand_channel) < 0:
			problems.append(_problem("ALLOC_UNKNOWN_DEMAND",
					"%s maps unknown demand channel '%s'" % [subject, row.demand_channel]))
		if row.unit.strip_edges() == "":
			problems.append(_problem("ALLOC_MISSING_UNIT",
					"%s has an empty unit string" % subject))
		if not is_finite(row.gain):
			problems.append(_problem("ALLOC_BAD_GAIN", "%s gain is not finite" % subject))
		if not is_finite(row.bias):
			problems.append(_problem("ALLOC_BAD_BIAS", "%s bias is not finite" % subject))
		if row.output_min > row.output_max:
			problems.append(_problem("ALLOC_BAD_OUTPUT_RANGE",
					"%s output_min %.4f > output_max %.4f" % [subject, row.output_min, row.output_max]))
		if row.demand_min > row.demand_max:
			problems.append(_problem("ALLOC_BAD_DEMAND_RANGE",
					"%s demand_min %.4f > demand_max %.4f" % [subject, row.demand_min, row.demand_max]))
	return problems


## KA-58 L2 — validation for a multi-input mixing row.
func _validate_mix_row(row: VehicleActuatorChannelDef, subject: String,
		problems: Array[Dictionary]) -> void:
	if row.mix_gains.size() != row.mix_channels.size():
		problems.append(_problem("ALLOC_MIX_LENGTH_MISMATCH",
				"%s has %d mix_channels but %d mix_gains"
				% [subject, row.mix_channels.size(), row.mix_gains.size()]))
	var all_zero: bool = true
	for index in row.mix_channels.size():
		var channel: StringName = row.mix_channels[index]
		if VehicleControlDemand.channel_index(channel) < 0:
			problems.append(_problem("ALLOC_UNKNOWN_DEMAND",
					"%s mix term[%d] is unknown demand channel '%s'" % [subject, index, channel]))
		if index < row.mix_gains.size():
			var coefficient: float = row.mix_gains[index]
			if not is_finite(coefficient):
				problems.append(_problem("ALLOC_MIX_BAD_GAIN",
						"%s mix_gains[%d] is not finite" % [subject, index]))
			elif not is_zero_approx(coefficient):
				all_zero = false
	if all_zero and not row.mix_channels.is_empty():
		# Legal but almost always a mistake: the row collapses to a constant bias.
		problems.append({
			"severity": "WARNING", "code": "ALLOC_MIX_ALL_ZERO",
			"subject": "control_allocation_profile",
			"message": "%s has all-zero mix gains - the channel becomes a constant %.4f"
					% [subject, row.bias]})


## Validates the table against the channels a vehicle definition declares
## (`provides_channels` across every module). A profile that writes a channel
## the vehicle cannot actuate is a configuration error, not a runtime surprise.
func validate_for_definition(definition: VehicleDefinition) -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if definition == null:
		problems.append(_problem("ALLOC_NO_DEFINITION", "definition is null"))
		return problems

	var available: Dictionary = {}
	for spec: VehicleModuleSpec in definition.all_modules():
		if spec == null:
			continue
		for channel: StringName in spec.provides_channels:
			available[channel] = true

	for index in allocation_rows.size():
		var row: VehicleActuatorChannelDef = allocation_rows[index]
		if row == null or row.channel_id == &"":
			continue
		if not available.has(row.channel_id):
			problems.append(_problem("ALLOC_CHANNEL_NOT_PROVIDED",
					"row[%d] '%s' is not provided by vehicle '%s' (declared channels: %s)"
					% [index, row.channel_id, definition.vehicle_id,
					_sorted_keys(available)]))
	return problems


## Channel ids this table writes, in row order. Deterministic.
func channel_ids() -> Array[StringName]:
	var ids: Array[StringName] = []
	for row: VehicleActuatorChannelDef in allocation_rows:
		if row != null and row.channel_id != &"":
			ids.append(row.channel_id)
	return ids


## Row for a channel, or null.
func find_row(channel_id: StringName) -> VehicleActuatorChannelDef:
	for row: VehicleActuatorChannelDef in allocation_rows:
		if row != null and row.channel_id == channel_id:
			return row
	return null


func describe() -> String:
	var parts: PackedStringArray = []
	for row: VehicleActuatorChannelDef in allocation_rows:
		if row == null:
			continue
		if row.is_mix_row():
			var terms: PackedStringArray = []
			for i in row.mix_channels.size():
				var coefficient: float = row.mix_gains[i] if i < row.mix_gains.size() else 0.0
				terms.append("%+.3f*%s" % [coefficient, row.mix_channels[i]])
			parts.append("%s<-[%s] clamp[%.3f,%.3f]" % [
				row.channel_id, " ".join(terms), row.output_min, row.output_max])
		else:
			parts.append("%s<-%s gain=%.4f clamp[%.3f,%.3f]" % [
				row.channel_id, row.demand_channel, row.gain, row.output_min, row.output_max])
	return "%s rows=%d %s" % [profile_id, allocation_rows.size(), ", ".join(parts)]


static func _sorted_keys(dict: Dictionary) -> String:
	var keys: Array[String] = []
	for key in dict.keys():
		keys.append(String(key))
	keys.sort()
	return ", ".join(keys)


func _problem(code: String, message: String) -> Dictionary:
	return {"severity": "ERROR", "code": code, "subject": "control_allocation_profile",
			"message": message}
