extends Resource
class_name VehicleDefinition

## The composition list for one vehicle: which modules it is built from, which
## profiles describe it, which visual scene represents it.
##
## It composes, it does not compute. No runtime values (current RPM, energy
## left, current thrust) may be stored here: the same resource can be referenced
## by several instances, and writing runtime state into it would leak between
## them.
##
## Contains no machine specific fields. If a value only makes sense for one
## kind of vehicle it belongs in that module's config, not here.

enum Tier {
	ARCADE,
	ASSISTED,
	DETAILED_LITE,
}

@export var vehicle_id: StringName = &""
@export var display_name: String = ""
@export var version: int = 1
@export var simulation_tier: Tier = Tier.ASSISTED

## Phase 2D (2D-01): coarse FAMILY the vehicle belongs to, e.g. "rotorcraft",
## "ground", "fixed_wing". Deliberately a free-form StringName and NOT an enum:
## the framework must not grow a closed list of vehicle kinds, because adding a
## kind would then be a framework change instead of a definition change. It is
## descriptive metadata for tools and diagnostics only - no runtime branch may
## depend on it.
@export var vehicle_class: StringName = &""

## Phase 2D: precision tier override. -1 = follow `simulation_tier`. The two are
## not independent concepts (precision IS the tier); this exists so a definition
## can say "assisted handling, detailed-lite physics" without duplicating the
## enum, and it is resolved by effective_precision_tier().
@export var precision_tier: int = -1

## Visual only: no rigid body, no logic nodes.
## OPTIONAL (Phase 1.1.1): a vehicle is flyable without art - a test rig, a grey
## box, a headless build. Nothing in the physics path may depend on it.
@export var visual_scene: PackedScene = null
## Required when visual_scene is set; meaningless (and ignored) when it is null.
@export var visual_rig_map: VisualRigMap = null

## Collision geometry, independent of the visual scene (Phase 1.1.1).
## A vehicle may have collision with no visual scene at all; it must never be
## left without collision, so this field is required.
@export var collision_profile: CollisionProfile = null

@export var physical_profile: PhysicalProfile = null
@export var handling_profile: HandlingProfile = null
@export var control_profile: ControlProfile = null
@export var camera_profile: CameraProfile = null

@export var propulsion_modules: Array[VehicleModuleSpec] = []
## LIFT and THRUST modules both live here (Phase 1.1): "what pushes this thing
## up / forward" is one compositional slot. Separate lift_modules/thrust_modules
## arrays forced every new force producer (rocket, anti-gravity pad, vector
## thruster) to add another array to the definition instead of just a module.
@export var force_modules: Array[VehicleModuleSpec] = []
@export var control_modules: Array[VehicleModuleSpec] = []
@export var assist_modules: Array[VehicleModuleSpec] = []
@export var utility_modules: Array[VehicleModuleSpec] = []

## Phase 2D (2D-01): explicit module SLOTS. Empty means "one slot per module in
## the five convenience arrays above" (the Phase 1 form, still valid). Non-empty
## means this definition wants per-slot control: an id override for a second
## mount of the same spec, `enabled`, a per-slot config resource, or a mounting
## anchor. See VehicleModuleInstanceSpec for why a slot is not a spec.
@export var module_instances: Array[VehicleModuleInstanceSpec] = []

@export_multiline var notes: String = ""


func tier_name() -> String:
	match simulation_tier:
		Tier.ARCADE:
			return "ARCADE"
		Tier.ASSISTED:
			return "ASSISTED"
		Tier.DETAILED_LITE:
			return "DETAILED_LITE"
	return "UNKNOWN"


## Phase 2D: the tier the simulation actually runs at.
func effective_precision_tier() -> int:
	return simulation_tier if precision_tier < 0 else precision_tier


## Phase 2D: the module slots this definition really describes.
##
## Definition order is preserved, and the five convenience arrays still work -
## they are expanded into slots with default settings. The assembly only ever
## looks at slots, so there is exactly ONE code path for both forms.
func resolved_instances() -> Array[VehicleModuleInstanceSpec]:
	var out: Array[VehicleModuleInstanceSpec] = []
	if not module_instances.is_empty():
		for slot: VehicleModuleInstanceSpec in module_instances:
			if slot != null:
				out.append(slot)
		return out
	for group: Array[VehicleModuleSpec] in [propulsion_modules, force_modules,
			control_modules, assist_modules, utility_modules]:
		for module: VehicleModuleSpec in group:
			if module == null:
				continue
			var slot := VehicleModuleInstanceSpec.new()
			slot.spec = module
			out.append(slot)
	return out


func all_modules() -> Array[VehicleModuleSpec]:
	var out: Array[VehicleModuleSpec] = []
	for slot: VehicleModuleInstanceSpec in resolved_instances():
		if slot.spec != null and not out.has(slot.spec):
			out.append(slot.spec)
	return out


func modules_of_category(category: int) -> Array[VehicleModuleSpec]:
	var out: Array[VehicleModuleSpec] = []
	for slot: VehicleModuleInstanceSpec in resolved_instances():
		if slot.spec != null and slot.spec.category == category and not out.has(slot.spec):
			out.append(slot.spec)
	return out


func module_ids() -> Array[StringName]:
	var ids: Array[StringName] = []
	for slot: VehicleModuleInstanceSpec in resolved_instances():
		if slot != null:
			ids.append(slot.resolved_id())
	return ids


## Enabled control slots only. A disabled module cannot steer, so it must not be
## a legal target for `ControlProfile.control_module_id` either — otherwise a
## definition could name a disabled controller and every check would agree.
func control_module_ids() -> Array[StringName]:
	var ids: Array[StringName] = []
	for slot: VehicleModuleInstanceSpec in resolved_instances():
		if slot != null and slot.enabled and slot.spec != null \
				and slot.spec.category == VehicleModuleSpec.Category.CONTROL:
			ids.append(slot.resolved_id())
	return ids


## Every declared control slot, enabled or not. Diagnostics use this to tell
## "unknown module" apart from "module exists but is disabled".
func all_control_module_ids() -> Array[StringName]:
	var ids: Array[StringName] = []
	for slot: VehicleModuleInstanceSpec in resolved_instances():
		if slot != null and slot.spec != null \
				and slot.spec.category == VehicleModuleSpec.Category.CONTROL:
			ids.append(slot.resolved_id())
	return ids


func assist_module_ids() -> Array[StringName]:
	var ids: Array[StringName] = []
	for slot: VehicleModuleInstanceSpec in resolved_instances():
		if slot != null and slot.enabled and slot.spec != null \
				and slot.spec.category == VehicleModuleSpec.Category.ASSIST:
			ids.append(slot.resolved_id())
	return ids


func all_assist_module_ids() -> Array[StringName]:
	var ids: Array[StringName] = []
	for slot: VehicleModuleInstanceSpec in resolved_instances():
		if slot != null and slot.spec != null \
				and slot.spec.category == VehicleModuleSpec.Category.ASSIST:
			ids.append(slot.resolved_id())
	return ids


## Structural checks only. Capability checks live in ModuleCompatibilityValidator.
## Returns [{severity, code, subject, message}]; empty array means structurally valid.
func validate_structure() -> Array[Dictionary]:
	var problems: Array[Dictionary] = []

	if vehicle_id == &"":
		problems.append(_problem("DEF_MISSING_ID", "", "vehicle_id is empty"))
	if display_name.is_empty():
		problems.append(_problem("DEF_MISSING_NAME", String(vehicle_id), "display_name is empty"))
	# Presence is judged on the SLOTS the assembly will actually build, not on
	# which convenience array an author happened to use.
	var slots := resolved_instances()
	var has_control := false
	var has_force := false
	var has_propulsion := false
	# Phase 2D closeout FIX-01: only ENABLED slots can satisfy a requirement.
	# A disabled control module still occupies a slot but cannot steer, so
	# counting it would let a vehicle reach READY with nothing driving it.
	# The disabled counts are kept apart so the message can say "declared but
	# disabled" instead of the misleading "none declared".
	var declared_control := false
	var declared_force := false
	for slot: VehicleModuleInstanceSpec in slots:
		if slot.spec == null:
			continue
		var is_control := slot.spec.category == VehicleModuleSpec.Category.CONTROL
		var is_force := slot.spec.category == VehicleModuleSpec.Category.LIFT \
				or slot.spec.category == VehicleModuleSpec.Category.THRUST
		if is_control:
			declared_control = true
		elif is_force:
			declared_force = true
		if not slot.enabled:
			continue
		if is_control:
			has_control = true
		elif is_force:
			has_force = true
		elif slot.spec.category == VehicleModuleSpec.Category.PROPULSION:
			has_propulsion = true
	if not has_control:
		if declared_control:
			problems.append(_problem("DEF_CONTROL_MODULES_DISABLED", String(vehicle_id),
					"every control module is disabled; a vehicle needs one enabled control module"))
		else:
			problems.append(_problem("DEF_NO_CONTROL_MODULE", String(vehicle_id),
					"no control module; a vehicle needs one control module"))
	if not has_force and not has_propulsion:
		if declared_force:
			problems.append(_problem("DEF_FORCE_MODULES_DISABLED", String(vehicle_id),
					"every force module is disabled and no propulsion module is enabled; nothing can produce a force"))
		else:
			problems.append(_problem("DEF_NO_FORCE_SOURCE", String(vehicle_id),
					"no propulsion and no force module; nothing can produce a force"))
	if physical_profile == null:
		problems.append(_problem("DEF_MISSING_PROFILE", "physical_profile", "physical_profile is null"))
	else:
		# Phase 2D closeout FIX-02: the physical profile is the one that writes to
		# the RigidBody3D, so it has to be validated HERE, before an assembly can
		# reach BODY_RESOLVED and touch the body. Each problem carries the field
		# name and the offending value; nothing is clamped or auto-corrected.
		problems.append_array(physical_profile.validate_profile())
	if handling_profile == null:
		problems.append(_problem("DEF_MISSING_PROFILE", "handling_profile", "handling_profile is null"))
	else:
		problems.append_array(handling_profile.validate_profile())
	if control_profile == null:
		problems.append(_problem("DEF_MISSING_PROFILE", "control_profile", "control_profile is null"))
	else:
		# Cross-check the declared control module against the slots: a profile that
		# names a module the definition does not contain is a copy-paste defect that
		# only surfaces at runtime otherwise.
		#
		# `CTRL_MISSING_ID` is deliberately NOT propagated here. It says the profile
		# does not select a control module at all, which is a property of the profile
		# (and an error when the profile is used on its own), not of the definition:
		# a definition may carry a control profile purely to hold tuning parameters
		# for a controller it does not name. Filtering it keeps the definition check
		# about the definition.
		#
		# Phase 2D closeout, second pass: `control_module_ids()` now lists only
		# ENABLED control slots, so naming a disabled one fails validation. The
		# generic "not in control_modules" message would be misleading there, so the
		# precise codes below replace it.
		var enabled_control := control_module_ids()
		var declared_control_ids := all_control_module_ids()
		var enabled_assist := assist_module_ids()
		var declared_assist := all_assist_module_ids()
		for problem: Dictionary in control_profile.validate_profile(
				enabled_control, enabled_assist):
			var code := String(problem.get("code", ""))
			if code == "CTRL_MISSING_ID":
				continue
			if code == "CTRL_UNKNOWN_MODULE" \
					and declared_control_ids.has(control_profile.control_module_id):
				problems.append(_problem("DEF_CONTROL_MODULE_DISABLED",
						String(control_profile.control_module_id),
						"control_profile selects control module '%s', which is disabled; a disabled controller cannot steer" % String(control_profile.control_module_id)))
				continue
			if code == "ASSIST_UNKNOWN_MODULE":
				var unknown_assist := _first_unknown_assist(control_profile, declared_assist)
				if unknown_assist != &"":
					problems.append(_problem("DEF_ASSIST_MODULE_DISABLED", String(unknown_assist),
							"control_profile selects assist module '%s', which is disabled" % String(unknown_assist)))
					continue
			problems.append(problem)
	if camera_profile != null:
		# Camera is genuinely optional (a headless test vehicle has none), but an
		# invalid one still has to be rejected rather than silently ignored.
		problems.append_array(camera_profile.validate_profile())
	# A visual scene is optional. What is NOT optional is a rig map for a scene
	# that exists: without it nothing can be animated from the physics state.
	if visual_scene != null and visual_rig_map == null:
		problems.append(_problem("DEF_MISSING_RIG_MAP", "visual_rig_map",
				"visual_scene is set but visual_rig_map is null"))
	if collision_profile == null:
		problems.append(_problem("DEF_MISSING_COLLISION", "collision_profile",
				"collision_profile is null; the vehicle cannot collide"))
	else:
		problems.append_array(collision_profile.validate_collision())

	var seen: Dictionary = {}
	# A spec declares ONE module_id, so in the slot form the same spec mounted
	# twice is legal as long as each slot overrides a distinct id. Judging spec
	# ids here would reject that; the slot loop below is the real check.
	if module_instances.is_empty():
		for module: VehicleModuleSpec in all_modules():
			var key := String(module.module_id)
			if key.is_empty():
				problems.append(_problem("DEF_MODULE_MISSING_ID", "?", "a module has an empty module_id"))
				continue
			if seen.has(key):
				problems.append(_problem("DEF_DUPLICATE_MODULE_ID", key,
						"module id '%s' appears more than once" % key))
			seen[key] = true

	# Phase 2D: slot-level checks. A duplicate SLOT id is the failure mode the
	# slot form introduces (same spec mounted twice); the array form cannot
	# express it because all_modules() de-duplicates by spec identity.
	if not module_instances.is_empty():
		var slot_seen: Dictionary = {}
		for slot: VehicleModuleInstanceSpec in module_instances:
			if slot == null:
				problems.append(_problem("DEF_NULL_MODULE", "module_instances",
						"module_instances contains a null slot"))
				continue
			problems.append_array(slot.validate_instance())
			var slot_id := String(slot.resolved_id())
			if slot_id.is_empty():
				continue
			if slot_seen.has(slot_id):
				problems.append(_problem("DEF_DUPLICATE_INSTANCE_ID", slot_id,
						"module slot id '%s' appears more than once" % slot_id))
			slot_seen[slot_id] = true

	problems.append_array(_category_check(propulsion_modules, VehicleModuleSpec.Category.PROPULSION, "propulsion_modules"))
	problems.append_array(_force_category_check(force_modules))
	problems.append_array(_category_check(control_modules, VehicleModuleSpec.Category.CONTROL, "control_modules"))
	problems.append_array(_category_check(assist_modules, VehicleModuleSpec.Category.ASSIST, "assist_modules"))

	for module: VehicleModuleSpec in all_modules():
		problems.append_array(module.validate_spec())

	return problems


## force_modules accepts LIFT and THRUST: "how does this thing stay up / move
## forward" is one question for the modeller, so one slot answers it.
func _force_category_check(group: Array[VehicleModuleSpec]) -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	for module: VehicleModuleSpec in group:
		if module == null:
			problems.append(_problem("DEF_NULL_MODULE", "force_modules",
					"force_modules contains a null module"))
			continue
		if module.category != VehicleModuleSpec.Category.LIFT \
				and module.category != VehicleModuleSpec.Category.THRUST:
			problems.append(_problem("DEF_MODULE_CATEGORY_MISMATCH", String(module.module_id),
					"module '%s' has category %d but is listed in force_modules (LIFT or THRUST only)" % [
						module.module_id, int(module.category)]))
	return problems


func _category_check(group: Array[VehicleModuleSpec], expected: int, label: String) -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	for module: VehicleModuleSpec in group:
		if module == null:
			problems.append(_problem("DEF_NULL_MODULE", label, "%s contains a null module" % label))
			continue
		if module.category != expected:
			problems.append(_problem("DEF_MODULE_CATEGORY_MISMATCH", String(module.module_id),
					"module '%s' has category %d but is listed in %s" % [
						module.module_id, int(module.category), label]))
	return problems


## Returns the first assist id the profile names that is DECLARED but disabled,
## or &"" when the problem is not one of those.
func _first_unknown_assist(profile: ControlProfile, declared: Array[StringName]) -> StringName:
	var enabled := assist_module_ids()
	for id: StringName in profile.assist_module_ids:
		if not enabled.has(id) and declared.has(id):
			return id
	return &""


func _problem(code: String, subject: String, message: String) -> Dictionary:
	return {"severity": "ERROR", "code": code, "subject": subject, "message": message}
