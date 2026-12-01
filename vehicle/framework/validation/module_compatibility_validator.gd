extends RefCounted
class_name ModuleCompatibilityValidator

## Static, side-effect free compatibility check for a VehicleDefinition.
##
## Design rules:
##   * never silently ignores a problem - every finding carries severity, code,
##     a subject and a human readable message;
##   * does not modify the definition;
##   * does not instantiate anything except a module scene, and only to inspect
##     its root type (the vehicle owns exactly one rigid body, so a module scene
##     must not be one);
##   * does not read physics state and does not run in _process.
##
## Vocabulary and rules: docs/vehicle_framework/MODULE_COMPATIBILITY_MATRIX_V1.md

## Capabilities the runtime guarantees to every vehicle. A module may require
## these without any module providing them: they come from VehicleMotionState,
## which every vehicle owns. measure.airspeed is ambient but may report
## airspeed_valid = false on vehicles without an air data model, so a lift module
## that needs it must check the flag rather than assume a value.
## The list itself lives in VehicleCapabilities.AMBIENT so docs and code cannot
## drift apart (Phase 1.1).
const AMBIENT_PROVIDER := &"<frame>"

const SEVERITY_ERROR := "ERROR"
const SEVERITY_WARNING := "WARNING"
const SEVERITY_INFO := "INFO"


static func validate(definition: VehicleDefinition) -> Array[Dictionary]:
	var diagnostics: Array[Dictionary] = []
	if definition == null:
		diagnostics.append(_diag(SEVERITY_ERROR, "DEF_NULL", "",
				"definition is null; nothing to validate"))
		return diagnostics

	# 1. structural rules live with the resource; forward them unchanged.
	diagnostics.append_array(definition.validate_structure())

	var modules: Array[VehicleModuleSpec] = definition.all_modules()

	# 2. capability index
	var providers: Dictionary = {}      # capability StringName -> Array[StringName]
	var channel_writers: Dictionary = {} # channel StringName -> Array[StringName]
	var channel_readers: Dictionary = {} # channel StringName -> Array[StringName]
	var energy_provided := false

	for module: VehicleModuleSpec in modules:
		for cap: StringName in module.provides:
			if not providers.has(cap):
				providers[cap] = []
			var owners: Array = providers[cap]
			owners.append(module.module_id)
			if String(cap).begins_with("energy."):
				energy_provided = true
		for ch: StringName in module.provides_channels:
			_add_to(channel_writers, ch, module.module_id)
		for ch: StringName in module.requires_channels:
			_add_to(channel_readers, ch, module.module_id)

	# 2a. each module validates its own required fields (id, name, scene,
	# capability, channel). Forwarded as ERRORs: an incomplete module spec is not
	# a warning, it is a definition that cannot be built.
	for module: VehicleModuleSpec in modules:
		for problem: Dictionary in module.validate_spec():
			diagnostics.append(_diag(SEVERITY_ERROR,
					String(problem.get("code", "MODULE_SPEC_INVALID")),
					String(problem.get("subject", module.module_id)),
					String(problem.get("message", ""))))

	# 2b. ambient capabilities are provided by the frame itself
	for cap: StringName in VehicleCapabilities.AMBIENT:
		if not providers.has(cap):
			providers[cap] = [AMBIENT_PROVIDER]

	# 2c. typo guard: capability strings outside the vocabulary used to fail
	# silently as "no provider". A typo is a WARNING, not an ERROR, because a
	# prototype module may legitimately invent a capability before the vocabulary
	# catches up - but it must never be invisible.
	for module: VehicleModuleSpec in modules:
		for cap: StringName in module.provides + module.requires + module.requires_any \
				+ module.conflicts:
			if not VehicleCapabilities.is_known(cap):
				diagnostics.append(_diag(SEVERITY_WARNING, "CAP_UNKNOWN",
						String(module.module_id),
						"module '%s' uses capability '%s', which is not in the vocabulary." % [
							module.module_id, cap]))

	# 2d. channel vocabulary (Phase 1.1.1). Channels are a separate namespace from
	# capabilities, so a misspelled channel must not be reported as "no provider":
	# that would hide a typo behind a plausible-looking wiring complaint.
	#   provides_channels / requires_channels : registered channel.* only
	#   modifies_channels                    : channel.* (overwrite) or bias.* (stack)
	for module: VehicleModuleSpec in modules:
		for ch: StringName in module.provides_channels + module.requires_channels:
			if not VehicleCapabilities.is_known(ch):
				diagnostics.append(_diag(SEVERITY_ERROR, "CHANNEL_UNKNOWN",
						String(module.module_id),
						"module '%s' declares channel '%s', which is not registered." % [
							module.module_id, ch]))
			elif not VehicleCapabilities.is_channel(ch):
				diagnostics.append(_diag(SEVERITY_ERROR, "CHANNEL_KIND_INVALID",
						String(module.module_id),
						"module '%s' declares '%s' as a channel; only channel.* may be provided or required." % [
							module.module_id, ch]))
		for ch: StringName in module.modifies_channels:
			if not VehicleCapabilities.is_known(ch):
				diagnostics.append(_diag(SEVERITY_ERROR, "CHANNEL_UNKNOWN",
						String(module.module_id),
						"module '%s' modifies channel '%s', which is not registered." % [
							module.module_id, ch]))
			elif not (VehicleCapabilities.is_channel(ch) or VehicleCapabilities.is_bias(ch)):
				diagnostics.append(_diag(SEVERITY_ERROR, "CHANNEL_KIND_INVALID",
						String(module.module_id),
						"module '%s' modifies '%s'; only channel.* or bias.* may be modified." % [
							module.module_id, ch]))

	# 3. per-module capability requirements
	for module: VehicleModuleSpec in modules:
		for cap: StringName in module.requires:
			if not providers.has(cap):
				diagnostics.append(_diag(SEVERITY_ERROR, "CAP_REQUIRED_MISSING",
						String(module.module_id),
						"module '%s' requires '%s', but no module provides it." % [
							module.module_id, cap]))

	# 3b. OR groups: at least one alternative must be provided
	for module: VehicleModuleSpec in modules:
		if module.requires_any.is_empty():
			continue
		var satisfied := false
		for cap: StringName in module.requires_any:
			if providers.has(cap):
				satisfied = true
				break
		if not satisfied:
			diagnostics.append(_diag(SEVERITY_ERROR, "CAP_ANY_UNMET",
					String(module.module_id),
					"module '%s' needs one of [%s], but none is provided." % [
						module.module_id, VehicleCapabilities.name_of_list(module.requires_any)]))

	# 4. declared conflicts
	for module: VehicleModuleSpec in modules:
		for cap: StringName in module.conflicts:
			if not providers.has(cap):
				continue
			for other: StringName in providers[cap]:
				if other == module.module_id:
					continue
				diagnostics.append(_diag(SEVERITY_ERROR, "CAP_CONFLICT",
						String(module.module_id),
						"module '%s' conflicts with '%s' on '%s'." % [
							module.module_id, other, cap]))

	# 5. simulation tier support
	for module: VehicleModuleSpec in modules:
		if not module.supports_tier(int(definition.simulation_tier)):
			diagnostics.append(_diag(SEVERITY_ERROR, "TIER_UNSUPPORTED",
					String(module.module_id),
					"module '%s' does not support tier %s." % [
						module.module_id, definition.tier_name()]))

	# 6. a module scene must not contain a rigid body anywhere (single owner rule).
	# Checking only the root was not enough: a module scene could hide a body one
	# level down and the vehicle would still end up with two integrators
	# (Phase 1.1.1). StaticBody3D / Area3D / CollisionShape3D are allowed - they
	# do not own an integrator.
	for module: VehicleModuleSpec in modules:
		if module.module_scene == null:
			continue
		var body_path := _find_body_in_scene(module.module_scene)
		if not body_path.is_empty():
			diagnostics.append(_diag(SEVERITY_ERROR, "MODULE_SCENE_IS_BODY",
					String(module.module_id),
					"module scene of '%s' contains RigidBody3D at '%s'; a vehicle may own only one body." % [
						module.module_id, body_path]))

	# 7. the control module must find a force producer for its execution semantics
	for module: VehicleModuleSpec in definition.control_modules:
		if module == null:
			continue
		for cap: StringName in module.requires:
			var name := String(cap)
			if not (name.begins_with("lift.") or name.begins_with("thrust.")):
				continue
			if not providers.has(cap):
				diagnostics.append(_diag(SEVERITY_ERROR, "CONTROL_REQUIREMENT_UNMET",
						String(module.module_id),
						"controller '%s' needs '%s', but no lift/thrust module provides it." % [
							module.module_id, cap]))

	# 8. channels: a consumer without a writer breaks the chain (error),
	#    a writer nobody consumes is only a smell (warning).
	for ch: StringName in channel_readers.keys():
		if not channel_writers.has(ch):
			diagnostics.append(_diag(SEVERITY_ERROR, "CHANNEL_UNPROVIDED", String(ch),
					"channel '%s' is required by %s but no control module writes it." % [
						ch, _join(channel_readers[ch])]))
	for ch: StringName in channel_writers.keys():
		if not channel_readers.has(ch):
			diagnostics.append(_diag(SEVERITY_WARNING, "CHANNEL_UNCONSUMED", String(ch),
					"channel '%s' is written by %s but no lift/thrust module consumes it." % [
						ch, _join(channel_writers[ch])]))

	# 8b. assist composition: two assists rewriting the same ABSOLUTE channel at
	# the same priority have no defined order. This is an ordering smell, not a
	# broken vehicle, so it stays a WARNING (a vehicle with one assist never hits it).
	var assist_channels: Dictionary = {} # channel -> Array of [priority, module_id]
	for module: VehicleModuleSpec in definition.assist_modules:
		if module == null:
			continue
		for ch: StringName in module.modifies_channels:
			# bias.* is additive: several assists may contribute at the same
			# priority without any undefined order (Phase 1.1.1).
			if not VehicleCapabilities.is_channel(ch):
				continue
			if not assist_channels.has(ch):
				assist_channels[ch] = []
			var entries: Array = assist_channels[ch]
			entries.append([module.assist_priority, module.module_id])
	for ch: StringName in assist_channels.keys():
		var entries: Array = assist_channels[ch]
		for i: int in entries.size():
			for j: int in range(i + 1, entries.size()):
				var a: Array = entries[i]
				var b: Array = entries[j]
				if int(a[0]) != int(b[0]) or StringName(str(a[1])) == StringName(str(b[1])):
					continue
				diagnostics.append(_diag(SEVERITY_WARNING, "ASSIST_PRIORITY_AMBIGUOUS",
						String(ch),
						"assists '%s' and '%s' both rewrite '%s' at priority %d; order is undefined." % [
							a[1], b[1], ch, int(a[0])]))
		# an assist rewriting a channel nobody owns means it is correcting a
		# command that will never exist
		if String(ch).begins_with("channel.") and not channel_writers.has(ch):
			diagnostics.append(_diag(SEVERITY_WARNING, "ASSIST_CHANNEL_UNWRITTEN",
					String(ch),
					"assist rewrites channel '%s', but no control module writes it." % ch))

	# 9. control profile references
	if definition.control_profile != null:
		diagnostics.append_array(definition.control_profile.validate_profile(
				definition.control_module_ids(), definition.assist_module_ids()))

	# 10. visual bindings declared as required must exist in the map.
	# Skipped when there is no visual scene: with nothing to bind to, a stale rig
	# map is inert data, not a binding failure (Phase 1.1.1, V5).
	if definition.visual_scene == null:
		if definition.visual_rig_map != null:
			diagnostics.append(_diag(SEVERITY_WARNING, "VISUAL_RIG_MAP_WITHOUT_SCENE", "",
					"visual_rig_map is set but visual_scene is null; the map will not be applied."))
	elif definition.visual_rig_map != null:
		for semantic: StringName in definition.visual_rig_map.required_bindings:
			if not definition.visual_rig_map.has_binding(semantic):
				diagnostics.append(_diag(SEVERITY_ERROR, "VISUAL_BINDING_MISSING",
						String(semantic),
						"required visual binding '%s' has no target." % semantic))

	# 11. soft signals
	if not energy_provided:
		diagnostics.append(_diag(SEVERITY_WARNING, "ENERGY_SOURCE_ABSENT", "",
				"no module provides an energy source (energy.*); only acceptable for debug vehicles."))
	if definition.propulsion_modules.is_empty() and not definition.force_modules.is_empty():
		diagnostics.append(_diag(SEVERITY_INFO, "NO_PROPULSION", "",
				"vehicle has lift modules but no propulsion module; check that lift does not need shaft power."))

	return diagnostics


## Convenience: true when no ERROR is present (warnings and info still print).
static func is_valid(diagnostics: Array[Dictionary]) -> bool:
	for d: Dictionary in diagnostics:
		if String(d.get("severity", "")) == SEVERITY_ERROR:
			return false
	return true


static func count_by_severity(diagnostics: Array[Dictionary], severity: String) -> int:
	var n := 0
	for d: Dictionary in diagnostics:
		if String(d.get("severity", "")) == severity:
			n += 1
	return n


static func format_report(diagnostics: Array[Dictionary]) -> String:
	if diagnostics.is_empty():
		return "OK: no findings."
	var lines: PackedStringArray = []
	for d: Dictionary in diagnostics:
		lines.append("[%s] %s %s" % [d.get("severity", "?"), d.get("code", "?"), d.get("message", "")])
	return "\n".join(lines)


static func _add_to(index: Dictionary, key: StringName, module_id: StringName) -> void:
	if not index.has(key):
		index[key] = []
	var list: Array = index[key]
	if not list.has(module_id):
		list.append(module_id)


static func _join(ids: Array) -> String:
	var parts: PackedStringArray = []
	for id: Variant in ids:
		parts.append(String(id))
	return ", ".join(parts)


## Returns the path of the first RigidBody3D anywhere under the instanced scene,
## or "" when the scene owns no body. The path is scene-relative ("." for the root).
static func _find_body_in_scene(scene: PackedScene) -> String:
	if scene == null:
		return ""
	var instance: Node = scene.instantiate()
	if instance == null:
		return ""
	var found := _find_body_recursive(instance, instance)
	instance.free()
	return found


static func _find_body_recursive(node: Node, root: Node) -> String:
	if node is RigidBody3D:
		return "." if node == root else String(root.get_path_to(node))
	for child: Node in node.get_children():
		var hit := _find_body_recursive(child, root)
		if not hit.is_empty():
			return hit
	return ""


static func _diag(severity: String, code: String, subject: String, message: String) -> Dictionary:
	return {"severity": severity, "code": code, "subject": subject, "message": message}
