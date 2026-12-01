extends Resource
class_name ControlProfile

## Which control module drives this vehicle, which assists are attached, and the
## module specific parameters.
##
## The parameters dictionary is intentionally opaque: the framework only checks
## that the referenced module exists. A conscious trade-off - the alternative is
## either one giant resource with every machine's knobs (Phase 0 P0-5) or a
## resource type per module (dozens of empty files). Neither is bought today.

## Must exist in VehicleDefinition.control_modules.
@export var control_module_id: StringName = &""

## Must exist in VehicleDefinition.assist_modules.
@export var assist_module_ids: Array[StringName] = []

## Starting semantic mode; empty means "the control module decides".
@export var initial_mode: StringName = &""

## Module specific tuning. Keys are module-defined.
@export var parameters: Dictionary = {}

## Phase 2C: how a VehicleControlDemand becomes actuator channels. Optional — a
## vehicle whose control module still writes its actuators directly leaves this
## null and keeps the legacy path. Split from `parameters` on purpose: the
## allocation table is a typed, validated graph of channels, not a free-form bag.
@export var allocation_profile: VehicleControlAllocationProfile = null


func validate_profile(control_ids: Array[StringName] = [],
		assist_ids: Array[StringName] = []) -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if control_module_id == &"":
		problems.append(_problem("CTRL_MISSING_ID", "control_module_id is empty"))
	elif not control_ids.is_empty() and not control_ids.has(control_module_id):
		problems.append(_problem("CTRL_UNKNOWN_MODULE",
				"control_module_id '%s' is not in control_modules" % control_module_id))
	for id: StringName in assist_module_ids:
		if assist_ids.is_empty():
			problems.append(_problem("ASSIST_MISSING", "assist '%s' declared but no assist module exists" % id))
		elif not assist_ids.has(id):
			problems.append(_problem("ASSIST_UNKNOWN_MODULE",
					"assist '%s' is not in assist_modules" % id))
	return problems


func _problem(code: String, message: String) -> Dictionary:
	return {"severity": "ERROR", "code": code, "subject": "control_profile", "message": message}
