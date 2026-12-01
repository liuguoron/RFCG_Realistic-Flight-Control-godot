extends Resource
class_name VehicleModuleInstanceSpec

## Phase 2D: ONE module SLOT in a vehicle definition.
##
## Why this exists (2D-01). A VehicleModuleSpec is SHARED static data: two
## vehicles may use the same "rotor" spec, and the same vehicle may mount the
## spec twice (left/right thruster). Everything that differs between slots -
## which one is enabled, its own parameter resource, where it is mounted - cannot
## live on the shared spec without teleporting one vehicle's setup into another.
##
## So a definition holds SLOTS:
##   spec              the shared contract (capabilities, channels, scene)
##   module_id_override  only when the same spec is mounted twice
##   enabled           a slot can be switched off without deleting the spec
##   module_config     per-slot parameter resource (overrides spec.module_config)
##   attachment_target body-relative anchor this slot is mounted at
##   init_order        deterministic ordering for creation (lower first)
##
## Empty `module_id_override` means "use spec.module_id". Empty
## `attachment_target` means "no anchor" - a module that needs one declares it
## and the assembly fails with a readable error if the target is missing.
##
## `attachment_target` is RELATIVE TO THE VEHICLE BODY, never absolute: an
## absolute path pins the definition to one scene layout, which is the exact
## coupling this phase removes.

@export var spec: VehicleModuleSpec = null

## Set only when the same spec is mounted more than once in this vehicle.
@export var module_id_override: StringName = &""

@export var enabled: bool = true

## Per-slot parameters. Null means "use spec.module_config".
@export var module_config: Resource = null

## Body-relative node path of the mounting anchor (empty = none).
@export var attachment_target: StringName = &""

## Creation order among sibling slots; ties fall back to definition order.
@export var init_order: int = 0


func resolved_id() -> StringName:
	if module_id_override != &"":
		return module_id_override
	if spec != null:
		return spec.module_id
	return &""


## The parameter resource this slot actually uses.
func resolved_config() -> Resource:
	if module_config != null:
		return module_config
	if spec != null:
		return spec.module_config
	return null


func validate_instance() -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if spec == null:
		problems.append(_problem("INSTANCE_MISSING_SPEC", "",
				"module slot has no spec; it cannot describe anything"))
		return problems
	if resolved_id() == &"":
		problems.append(_problem("INSTANCE_MISSING_ID", "",
				"module slot resolves to an empty module_id"))
	if String(attachment_target).begins_with("/"):
		problems.append(_problem("INSTANCE_ABSOLUTE_ATTACHMENT", String(resolved_id()),
				"attachment_target '%s' is absolute; it must be relative to the body" % [
					String(attachment_target)]))
	if not enabled and spec.category == VehicleModuleSpec.Category.CONTROL:
		# Not an error: a vehicle may legitimately be built with no pilot command
		# path (a towed trailer). The dependency pass decides whether anything
		# actually needed it.
		problems.append(_problem("INSTANCE_CONTROL_DISABLED", String(resolved_id()),
				"control slot is disabled; channels it wrote will have no writer"))
		problems[-1]["severity"] = "WARNING"
	return problems


func describe() -> String:
	return "slot[%s] spec=%s enabled=%s anchor=%s" % [
		String(resolved_id()),
		String(spec.module_id) if spec != null else "<null>",
		str(enabled),
		String(attachment_target) if attachment_target != &"" else "-",
	]


func _problem(code: String, subject: String, message: String) -> Dictionary:
	return {"severity": "ERROR", "code": code, "subject": subject, "message": message}
