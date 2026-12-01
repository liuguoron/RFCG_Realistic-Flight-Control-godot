extends SceneTree

## Phase 2C-03/§7 — allocation profile validation tests.
##
## A bad configuration must fail with a code and a message that names the row
## and the channel, not with "Invalid configuration" buried in a log. Every
## diagnostic code the profile can emit is exercised here.
##
##   & $godot --headless --fixed-fps 60 --path <proj> \
##       -s res://tests/vehicle_framework/control/verify_control_allocation_profile.gd

var _checks: int = 0
var _fails: int = 0


func _initialize() -> void:
	_test_clean_profile()
	_test_missing_id()
	_test_empty_rows()
	_test_null_row()
	_test_missing_channel()
	_test_duplicate_channel()
	_test_unknown_demand()
	_test_missing_unit()
	_test_bad_gain_and_bias()
	_test_bad_ranges()
	_test_channel_ids_order()
	_test_find_row()
	_test_definition_channel_check()
	_test_no_definition()
	_test_describe()
	_finish()


func _row(channel: StringName, demand: StringName) -> VehicleActuatorChannelDef:
	var row := VehicleActuatorChannelDef.new()
	row.channel_id = channel
	row.demand_channel = demand
	row.unit = "normalized"
	row.description = "test row"
	row.gain = 1.0
	row.output_min = -1.0
	row.output_max = 1.0
	row.demand_min = -1.0
	row.demand_max = 1.0
	return row


func _profile() -> VehicleControlAllocationProfile:
	var profile := VehicleControlAllocationProfile.new()
	profile.profile_id = &"mh6_test"
	profile.vehicle_id = &"mh6_test_vehicle"
	var rows: Array[VehicleActuatorChannelDef] = [
		_row(VehicleCapabilities.CH_COLLECTIVE, VehicleControlDemand.CH_VERTICAL),
		_row(VehicleCapabilities.CH_TAIL_COLLECTIVE, VehicleControlDemand.CH_YAW),
	]
	profile.allocation_rows = rows
	return profile


func _codes(problems: Array[Dictionary]) -> Array[String]:
	var out: Array[String] = []
	for entry in problems:
		out.append(String(entry.get("code", "")))
	return out


func _messages(problems: Array[Dictionary]) -> String:
	var parts: PackedStringArray = []
	for entry in problems:
		parts.append(String(entry.get("message", "")))
	return "\n".join(parts)


func _test_clean_profile() -> void:
	var problems: Array[Dictionary] = _profile().validate()
	_check("PROFILE_CLEAN_VALIDATES", problems.is_empty(),
			"problems=%s" % str(_codes(problems)))


func _test_missing_id() -> void:
	var profile := _profile()
	profile.profile_id = &""
	_check("PROFILE_MISSING_ID", _codes(profile.validate()).has("ALLOC_MISSING_ID"),
			str(_codes(profile.validate())))


func _test_empty_rows() -> void:
	var profile := VehicleControlAllocationProfile.new()
	profile.profile_id = &"empty"
	profile.allocation_rows = []
	_check("PROFILE_EMPTY_ROWS", _codes(profile.validate()).has("ALLOC_EMPTY"),
			str(_codes(profile.validate())))


func _test_null_row() -> void:
	var profile := _profile()
	profile.allocation_rows.append(null)
	var codes := _codes(profile.validate())
	_check("PROFILE_NULL_ROW", codes.has("ALLOC_NULL_ROW"), str(codes))


func _test_missing_channel() -> void:
	var profile := _profile()
	profile.allocation_rows.append(_row(&"", VehicleControlDemand.CH_PITCH))
	var codes := _codes(profile.validate())
	_check("PROFILE_MISSING_CHANNEL_ID", codes.has("ALLOC_MISSING_CHANNEL"), str(codes))


func _test_duplicate_channel() -> void:
	var profile := _profile()
	profile.allocation_rows.append(_row(VehicleCapabilities.CH_COLLECTIVE,
			VehicleControlDemand.CH_PITCH))
	var problems: Array[Dictionary] = profile.validate()
	_check("PROFILE_DUPLICATE_CHANNEL",
			_codes(problems).has("ALLOC_DUPLICATE_CHANNEL"), str(_codes(problems)))
	_check("PROFILE_DUPLICATE_MESSAGE_NAMES_ROWS",
			"row[0]" in _messages(problems) and "row[2]" in _messages(problems),
			_messages(problems))


func _test_unknown_demand() -> void:
	var profile := _profile()
	profile.allocation_rows.append(_row(VehicleCapabilities.CH_THROTTLE, &"torque"))
	var problems: Array[Dictionary] = profile.validate()
	_check("PROFILE_UNKNOWN_DEMAND",
			_codes(problems).has("ALLOC_UNKNOWN_DEMAND"), str(_codes(problems)))
	_check("PROFILE_UNKNOWN_DEMAND_MESSAGE_NAMES_CHANNEL",
			"torque" in _messages(problems), _messages(problems))


func _test_missing_unit() -> void:
	var profile := _profile()
	profile.allocation_rows[0].unit = "  "
	var codes := _codes(profile.validate())
	_check("PROFILE_MISSING_UNIT", codes.has("ALLOC_MISSING_UNIT"), str(codes))


func _test_bad_gain_and_bias() -> void:
	var profile := _profile()
	profile.allocation_rows[0].gain = NAN
	profile.allocation_rows[1].bias = INF
	var codes := _codes(profile.validate())
	_check("PROFILE_BAD_GAIN", codes.has("ALLOC_BAD_GAIN"), str(codes))
	_check("PROFILE_BAD_BIAS", codes.has("ALLOC_BAD_BIAS"), str(codes))


func _test_bad_ranges() -> void:
	var profile := _profile()
	profile.allocation_rows[0].output_min = 2.0
	profile.allocation_rows[0].output_max = -2.0
	profile.allocation_rows[1].demand_min = 1.0
	profile.allocation_rows[1].demand_max = -1.0
	var codes := _codes(profile.validate())
	_check("PROFILE_BAD_OUTPUT_RANGE", codes.has("ALLOC_BAD_OUTPUT_RANGE"), str(codes))
	_check("PROFILE_BAD_DEMAND_RANGE", codes.has("ALLOC_BAD_DEMAND_RANGE"), str(codes))


func _test_channel_ids_order() -> void:
	var profile := _profile()
	profile.allocation_rows.append(_row(VehicleCapabilities.CH_CYCLIC_PITCH,
			VehicleControlDemand.CH_PITCH))
	var ids: Array[StringName] = profile.channel_ids()
	_check("PROFILE_CHANNEL_IDS_ROW_ORDER",
			ids.size() == 3
			and ids[0] == VehicleCapabilities.CH_COLLECTIVE
			and ids[1] == VehicleCapabilities.CH_TAIL_COLLECTIVE
			and ids[2] == VehicleCapabilities.CH_CYCLIC_PITCH,
			"ids=%s" % str(ids))


func _test_find_row() -> void:
	var profile := _profile()
	var found: VehicleActuatorChannelDef = profile.find_row(VehicleCapabilities.CH_COLLECTIVE)
	var missing: VehicleActuatorChannelDef = profile.find_row(&"channel.teleport")
	_check("PROFILE_FIND_ROW",
			found != null and found.demand_channel == VehicleControlDemand.CH_VERTICAL
			and missing == null,
			"found=%s missing=%s" % [str(found != null), str(missing == null)])


func _test_definition_channel_check() -> void:
	var spec := VehicleModuleSpec.new()
	spec.module_id = &"test.module"
	spec.provides_channels = [VehicleCapabilities.CH_COLLECTIVE]
	var definition := VehicleDefinition.new()
	definition.vehicle_id = &"mh6_test_vehicle"
	definition.force_modules = [spec]
	var problems: Array[Dictionary] = _profile().validate_for_definition(definition)
	_check("PROFILE_DEFINITION_MISSING_CHANNEL",
			_codes(problems).has("ALLOC_CHANNEL_NOT_PROVIDED"), str(_codes(problems)))
	_check("PROFILE_DEFINITION_MESSAGE_NAMES_CHANNEL_AND_VEHICLE",
			"channel.tail_collective" in _messages(problems)
			and "mh6_test_vehicle" in _messages(problems),
			_messages(problems))

	var full_spec := VehicleModuleSpec.new()
	full_spec.module_id = &"test.module.full"
	full_spec.provides_channels = [VehicleCapabilities.CH_COLLECTIVE,
			VehicleCapabilities.CH_TAIL_COLLECTIVE]
	var full := VehicleDefinition.new()
	full.vehicle_id = &"mh6_test_vehicle"
	full.force_modules = [full_spec]
	_check("PROFILE_DEFINITION_CLEAN", _profile().validate_for_definition(full).is_empty(),
			str(_codes(_profile().validate_for_definition(full))))


func _test_no_definition() -> void:
	_check("PROFILE_NO_DEFINITION",
			_codes(_profile().validate_for_definition(null)).has("ALLOC_NO_DEFINITION"),
			str(_codes(_profile().validate_for_definition(null))))


func _test_describe() -> void:
	var text: String = _profile().describe()
	_check("PROFILE_DESCRIBE",
			text.contains("mh6_test") and text.contains("rows=2")
			and text.contains("channel.collective"),
			text)


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if not condition:
		_fails += 1
	print("PROFILE %s %s -> %s" % [name, detail, "PASS" if condition else "FAIL"])


func _finish() -> void:
	print("PROFILE_SUMMARY checks=%d fails=%d -> %s" % [
		_checks, _fails, "PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
