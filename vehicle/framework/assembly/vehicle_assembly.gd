extends RefCounted
class_name VehicleAssembly

## Phase 2D: turns a VehicleDefinition into a live, validated module graph.
##
## What this class IS:
##   * the only place that reads a definition, resolves the single body owner,
##     creates/binds module nodes, applies profiles, validates capabilities and
##     dependencies, and declares READY;
##   * a one-shot, initialisation-time operation. It never runs physics, never
##     owns a control law, never applies a force, and never updates modules per
##     frame except through the explicit `step_modules()` bridge a host runtime
##     may call.
##
## What this class is NOT:
##   * a container. There is no service locator, no reflection registry, no
##     plugin system. Modules are found from the definition, period;
##   * a second body owner. `body_owner` is the only RigidBody3D and stays the
##     only thing that applies forces (2B-03 ownership rules are untouched);
##   * a hot-swap system. Build once, teardown once.
##
## Lifecycle (2D-02):
##   UNINITIALIZED -> DEFINITION_VALIDATED -> BODY_RESOLVED -> MODULES_CREATED
##   -> MODULES_BOUND -> PROFILES_APPLIED -> DEPENDENCIES_VALIDATED -> READY
## Any failure -> FAILED, after rolling back everything this attempt created.
## A failed attempt never leaves a half-built vehicle that still drives: the
## created nodes are removed from the tree before the state changes to FAILED.
##
## The module ordering inside the physics frame is deliberately NOT this class's
## business. The MH-6 keeps its own `_physics_process` / `_integrate_forces`
## order (2B-01 D1-D3); the second configuration drives its modules from its own
## runtime. A framework-level "update all modules" loop would reorder both and is
## exactly the change 2C/2B spent three phases protecting against.

enum State {
	UNINITIALIZED,
	DEFINITION_VALIDATED,
	BODY_RESOLVED,
	MODULES_CREATED,
	MODULES_BOUND,
	PROFILES_APPLIED,
	DEPENDENCIES_VALIDATED,
	READY,
	FAILED,
}

var definition: VehicleDefinition = null
var body_owner: RigidBody3D = null
var visual_root: Node = null
var module_root: Node = null

var modules: Array[VehicleModuleInstance] = []
var diagnostics: Array[Dictionary] = []
var state: State = State.UNINITIALIZED
var attempt: int = 0
var last_error: String = ""

## Nodes the host scene owns and the assembly only binds (MH-6 transition).
var support_nodes: Dictionary = {}

## Per-build counters, so "created 3, bound 2" is a fact in the report.
var created_count: int = 0
var bound_count: int = 0
var collision_shapes_created: int = 0
var profiles_applied: int = 0
var step_calls: int = 0
var teardown_count: int = 0

var control_profile: ControlProfile = null
var camera_profile: CameraProfile = null

var _external: Dictionary = {}
var _by_id: Dictionary = {}
var _initialized: bool = false
var _motion_state: VehicleMotionState = null
var _command: VehicleCommand = null
var _accumulator: VehicleForceAccumulator = null

## Phase 2D closeout FIX-03: everything the assembly writes to the body is
## snapshotted first, so FAILED can restore the vehicle instead of leaving a
## half-configured body behind. Snapshot is taken at BODY_RESOLVED, i.e. before
## ANY profile write, and is only re-applied once per rollback.
var _body_snapshot: Dictionary = {}
var _body_snapshot_valid: bool = false
## Collision nodes this assembly created (profile shapes and/or a proxy scene
## instance). Only these are removed on rollback; the airframe's own colliders
## are never touched.
var _owned_collision_nodes: Array[Node] = []
var _proxy_instance: Node = null


## Configures one attempt. Does not touch the scene; build() does.
func configure(p_definition: VehicleDefinition,
		p_body: RigidBody3D,
		p_visual_root: Node = null,
		p_module_root: Node = null) -> void:
	definition = p_definition
	body_owner = p_body
	visual_root = p_visual_root if p_visual_root != null else p_body
	module_root = p_module_root
	modules.clear()
	_by_id.clear()
	diagnostics.clear()
	state = State.UNINITIALIZED
	last_error = ""
	created_count = 0
	bound_count = 0
	collision_shapes_created = 0
	profiles_applied = 0
	step_calls = 0
	control_profile = null
	camera_profile = null
	# A reused instance must not inherit ownership from a previous attempt: the
	# snapshot is re-taken at BODY_RESOLVED and the owned-node list only ever
	# describes the current build.
	_body_snapshot.clear()
	_body_snapshot_valid = false
	_owned_collision_nodes.clear()
	_proxy_instance = null


## Wires the runtime context handed to VehicleModuleBase modules. Optional: a
## definition whose modules are all EXTERNAL_NODE never needs it.
func set_module_context(p_state: VehicleMotionState,
		p_command: VehicleCommand,
		p_accumulator: VehicleForceAccumulator) -> void:
	_motion_state = p_state
	_command = p_command
	_accumulator = p_accumulator


## Host-owned node for a slot that declares EXTERNAL_NODE. Returns false when the
## assembly already built (registering after READY would be a silent rebind).
func register_external_node(module_id: StringName, node: Node) -> bool:
	if state != State.UNINITIALIZED and state != State.FAILED:
		_diag("ERROR", "ASSEMBLY_EXTERNAL_TOO_LATE", String(module_id),
				"cannot register external node '%s' after the assembly started (%s)" % [
					String(module_id), state_name()])
		return false
	if node == null:
		_diag("ERROR", "ASSEMBLY_EXTERNAL_NULL", String(module_id),
				"external node for '%s' is null" % String(module_id))
		return false
	_external[module_id] = node
	return true


## A node that takes part in the vehicle but is not a module (the MH-6
## transmission is the reference: real, bound, but it provides no capability and
## has no lifecycle of its own).
func register_support_node(name: StringName, node: Node) -> void:
	if node != null:
		support_nodes[name] = node


func build() -> bool:
	if body_owner == null:
		_diag("ERROR", "ASSEMBLY_BODY_MISSING", "", "assembly has no body owner")
		state = State.FAILED
		last_error = "no body owner"
		return false
	if state == State.READY:
		# Idempotent refusal instead of a silent second assembly: building twice
		# would register every module twice.
		_diag("ERROR", "ASSEMBLY_ALREADY_READY", String(definition.vehicle_id if definition else &""),
				"assembly is already READY; teardown() before rebuilding")
		return false
	if state == State.FAILED:
		# A previous attempt may have left nodes behind only if it crashed between
		# creation and rollback; rollback is cheap and idempotent.
		_remove_owned_module_nodes()
		_remove_owned_collision_nodes()
	diagnostics.clear()
	last_error = ""
	attempt += 1
	state = State.UNINITIALIZED

	if not _step_definition():
		return _fail_attempt("definition validation failed")
	state = State.DEFINITION_VALIDATED
	if not _step_body():
		return _fail_attempt("body resolution failed")
	state = State.BODY_RESOLVED
	if not _step_create_modules():
		return _fail_attempt("module creation failed")
	state = State.MODULES_CREATED
	if not _step_bind_modules():
		return _fail_attempt("module binding failed")
	state = State.MODULES_BOUND
	if not _step_apply_profiles():
		return _fail_attempt("profile application failed")
	state = State.PROFILES_APPLIED
	if not _step_validate_dependencies():
		return _fail_attempt("dependency validation failed")
	state = State.DEPENDENCIES_VALIDATED
	if not _step_activate():
		return _fail_attempt("module activation failed")
	state = State.READY
	_initialized = true
	return true


func is_ready() -> bool:
	return state == State.READY and _initialized


func state_name() -> String:
	match state:
		State.UNINITIALIZED: return "UNINITIALIZED"
		State.DEFINITION_VALIDATED: return "DEFINITION_VALIDATED"
		State.BODY_RESOLVED: return "BODY_RESOLVED"
		State.MODULES_CREATED: return "MODULES_CREATED"
		State.MODULES_BOUND: return "MODULES_BOUND"
		State.PROFILES_APPLIED: return "PROFILES_APPLIED"
		State.DEPENDENCIES_VALIDATED: return "DEPENDENCIES_VALIDATED"
		State.READY: return "READY"
		State.FAILED: return "FAILED"
	return "?"


# ------------------------------------------------------------------ pipeline

func _step_definition() -> bool:
	if definition == null:
		_diag("ERROR", "ASSEMBLY_DEFINITION_MISSING", "", "assembly has no definition")
		return false
	var problems := definition.validate_structure()
	var failed := false
	for problem: Dictionary in problems:
		var severity := String(problem.get("severity", "ERROR"))
		_diag(severity, String(problem.get("code", "ASSEMBLY_DEFINITION_INVALID")),
				String(problem.get("subject", "")), String(problem.get("message", "")))
		if severity == "ERROR":
			failed = true
	if definition.resolved_instances().is_empty():
		_diag("ERROR", "ASSEMBLY_NO_MODULES", String(definition.vehicle_id),
				"definition declares no module slots; an empty vehicle cannot be assembled")
		failed = true
	return not failed


func _step_body() -> bool:
	if body_owner == null:
		_diag("ERROR", "ASSEMBLY_BODY_MISSING", "", "no body owner")
		return false
	if not body_owner.is_inside_tree():
		# Not fatal by itself (a headless test may build before adding), but the
		# physical profile cannot be applied to a body outside the tree either.
		_diag("WARNING", "ASSEMBLY_BODY_NOT_IN_TREE", body_owner.name,
				"body owner '%s' is not inside the scene tree" % body_owner.name)
	var bodies := _collect_rigid_bodies(body_owner)
	if bodies.size() > 1:
		var names := PackedStringArray()
		for node: Node in bodies:
			names.append(String(node.get_path()))
		_diag("ERROR", "ASSEMBLY_BODY_MULTIPLE", body_owner.name,
				"a vehicle must own exactly one RigidBody3D, found %d: %s" % [
					bodies.size(), ", ".join(names)])
		return false
	for node: Node in _collect_nodes(body_owner):
		if node == body_owner:
			continue
		if node is RigidBody3D:
			_diag("ERROR", "ASSEMBLY_BODY_MULTIPLE", node.name,
					"module subtree contains a second RigidBody3D '%s'" % node.get_path())
			return false
	# FIX-03: snapshot BEFORE any profile write. From here on the assembly is the
	# only writer of these properties, and FAILED must put every one of them back.
	_capture_body_snapshot()
	return true


## Records the body properties the assembly may write. Anything added to
## _step_apply_profiles() must be added here too, or rollback silently leaks a
## half-applied configuration.
func _capture_body_snapshot() -> void:
	_body_snapshot = {
		"mass": body_owner.mass,
		"center_of_mass_mode": body_owner.center_of_mass_mode,
		"center_of_mass": body_owner.center_of_mass,
		"inertia": body_owner.inertia,
		"linear_damp_mode": body_owner.linear_damp_mode,
		"linear_damp": body_owner.linear_damp,
		"angular_damp_mode": body_owner.angular_damp_mode,
		"angular_damp": body_owner.angular_damp,
		"gravity_scale": body_owner.gravity_scale,
		"collision_layer": body_owner.collision_layer,
		"collision_mask": body_owner.collision_mask,
	}
	_body_snapshot_valid = true


func _restore_body_snapshot() -> void:
	if not _body_snapshot_valid or body_owner == null or not is_instance_valid(body_owner):
		return
	body_owner.mass = float(_body_snapshot["mass"])
	body_owner.center_of_mass_mode = int(_body_snapshot["center_of_mass_mode"])
	body_owner.center_of_mass = _body_snapshot["center_of_mass"]
	body_owner.inertia = _body_snapshot["inertia"]
	body_owner.linear_damp_mode = int(_body_snapshot["linear_damp_mode"])
	body_owner.linear_damp = float(_body_snapshot["linear_damp"])
	body_owner.angular_damp_mode = int(_body_snapshot["angular_damp_mode"])
	body_owner.angular_damp = float(_body_snapshot["angular_damp"])
	body_owner.gravity_scale = float(_body_snapshot["gravity_scale"])
	body_owner.collision_layer = int(_body_snapshot["collision_layer"])
	body_owner.collision_mask = int(_body_snapshot["collision_mask"])
	_body_snapshot_valid = false


func _step_create_modules() -> bool:
	var slots := definition.resolved_instances()
	var ordered := _ordered_slots(slots)
	var ok := true
	for slot: VehicleModuleInstanceSpec in ordered:
		if slot == null or slot.spec == null:
			continue  # already reported by validate_structure
		var instance := VehicleModuleInstance.new()
		instance.initialize(slot)
		if not slot.enabled:
			# A disabled slot is still a slot: it is recorded so dependency
			# diagnostics can say "provider exists but is disabled".
			instance.mark(VehicleModuleInstance.State.DISABLED)
			_add_instance(instance)
			continue

		var node: Node = _external.get(instance.instance_id)
		if node != null:
			instance.node = node
			instance.external = true
			instance.mark(VehicleModuleInstance.State.CREATED)
			bound_count += 1
			_add_instance(instance)
			continue

		if slot.spec.assembly_mode == VehicleModuleSpec.AssemblyMode.EXTERNAL_NODE:
			instance.add_error("ASSEMBLY_EXTERNAL_NOT_REGISTERED",
					"module '%s' declares EXTERNAL_NODE but no node was registered for it" % [
						String(instance.instance_id)])
			_merge_errors(instance)
			ok = false
			continue

		if slot.spec.module_scene == null:
			instance.add_error("ASSEMBLY_MODULE_SCENE_MISSING",
					"module '%s' has no scene and is not EXTERNAL_NODE" % String(instance.instance_id))
			_merge_errors(instance)
			ok = false
			continue

		var packed := slot.spec.module_scene.instantiate()
		if packed == null:
			instance.add_error("ASSEMBLY_MODULE_INSTANTIATE_FAILED",
					"module '%s' scene could not be instantiated" % String(instance.instance_id))
			_merge_errors(instance)
			ok = false
			continue
		if packed is RigidBody3D:
			instance.add_error("ASSEMBLY_MODULE_IS_RIGID_BODY",
					"module '%s' scene root is a RigidBody3D; a vehicle owns exactly one body" % [
						String(instance.instance_id)])
			_merge_errors(instance)
			packed.free()
			ok = false
			continue
		packed.name = _node_name_for(instance.instance_id)
		var parent: Node = module_root if module_root != null else body_owner
		parent.add_child(packed)
		instance.node = packed
		instance.external = false
		instance.mark(VehicleModuleInstance.State.CREATED)
		created_count += 1
		_add_instance(instance)
	return ok


## A rig map may mark anchors REQUIRED: a vehicle whose camera mount or hub
## marker cannot be resolved must not reach READY, because every consumer of the
## anchor would silently fall back to nothing.
func _validate_required_bindings(resolver: RigAnchorResolver) -> bool:
	var rig := definition.visual_rig_map if definition != null else null
	if rig == null:
		return true
	resolver.configure(rig, body_owner)
	resolver.set_visual_root(visual_root)
	var ok := true
	for semantic: StringName in rig.required_bindings:
		var res := resolver.resolve(semantic)
		if bool(res.get("ok", false)):
			continue
		_diag("ERROR", "ASSEMBLY_BIND_FAILED", String(semantic),
				"required anchor '%s' could not be resolved: %s" % [
					String(semantic), String(res.get("error", "unknown anchor"))])
		ok = false
	return ok


func _step_bind_modules() -> bool:
	var resolver := RigAnchorResolver.new()
	var ok := true
	if not _validate_required_bindings(resolver):
		ok = false
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.DISABLED:
			continue
		if instance.node == null:
			continue
		if instance.external and not _is_descendant_of(instance.node, body_owner):
			instance.add_error("ASSEMBLY_EXTERNAL_NOT_IN_VEHICLE",
					"external node '%s' for module '%s' is not under the body owner" % [
						instance.node.get_path(), String(instance.instance_id)])
			_merge_errors(instance)
			ok = false
			continue

		var target := instance.declaration.attachment_target
		if target != &"":
			var anchor := _resolve_attachment(definition, body_owner, visual_root, target, resolver)
			if not bool(anchor.get("ok", false)):
				var severity := "ERROR" if instance.spec.requires_attachment else "WARNING"
				_diag(severity, "ASSEMBLY_ATTACHMENT_TARGET_MISSING", String(instance.instance_id),
						"module '%s' anchor '%s': %s" % [
							String(instance.instance_id), String(target),
							String(anchor.get("error", ""))])
				if severity == "ERROR":
					ok = false
					continue
			else:
				instance.anchor_semantic = target
				instance.anchor_transform = anchor.get("transform", Transform3D.IDENTITY)
				if instance.node is Node3D and not instance.external:
					# A created module is PLACED at its anchor. A bound module is
					# where the scene author put it - moving it would move the
					# airframe's force application points (2B-01 revision B).
					(instance.node as Node3D).transform = instance.anchor_transform
		elif instance.spec.requires_attachment:
			instance.add_error("ASSEMBLY_ATTACHMENT_REQUIRED",
					"module '%s' requires an attachment anchor but its slot declares none" % [
						String(instance.instance_id)])
			_merge_errors(instance)
			ok = false
			continue

		if instance.node.has_method("module_bind"):
			var bind_ok: Variant = instance.node.call("module_bind", definition, instance.config)
			if bind_ok is bool and not bool(bind_ok):
				instance.add_error("ASSEMBLY_BIND_FAILED",
						"module '%s' module_bind() returned false" % String(instance.instance_id))
				_merge_errors(instance)
				ok = false
				continue
		instance.mark(VehicleModuleInstance.State.BOUND)
	return ok


func _step_apply_profiles() -> bool:
	var phys := definition.physical_profile
	if phys == null:
		return true
	# FIX-03 §3.4: the optional host hook runs BEFORE the assembly's own writes.
	# That makes the assembly the LAST writer of every property it snapshotted, so
	# _restore_body_snapshot() is authoritative. Whatever the hook writes itself
	# is outside assembly ownership and is deliberately not rolled back — the hook
	# is our own code contract, not an arbitrary plugin, and no body in this
	# project implements it today (the MH-6 owns its COM in _ready()).
	if body_owner.has_method("apply_vehicle_profiles"):
		_diag("INFO", "ASSEMBLY_EXTERNAL_PROFILE_HOOK", body_owner.name,
				"body implements apply_vehicle_profiles(); its own writes sit outside assembly rollback")
		body_owner.call("apply_vehicle_profiles", definition)
	if phys.mass > 0.0:
		body_owner.mass = phys.mass
	if phys.center_of_mass_offset != Vector3.ZERO:
		body_owner.center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
		body_owner.center_of_mass = phys.center_of_mass_offset
	if phys.inertia != Vector3.ZERO:
		body_owner.inertia = phys.inertia
	if phys.linear_damp != 0.0:
		body_owner.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
		body_owner.linear_damp = phys.linear_damp
	if phys.angular_damp != 0.0:
		body_owner.angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
		body_owner.angular_damp = phys.angular_damp
	if not is_equal_approx(phys.gravity_scale, 1.0):
		body_owner.gravity_scale = phys.gravity_scale
	if phys.apply_collision_layers:
		body_owner.collision_layer = phys.collision_layer
		body_owner.collision_mask = phys.collision_mask
	profiles_applied += 1

	collision_shapes_created = _apply_collision()
	if collision_shapes_created < 0:
		return false
	control_profile = definition.control_profile
	camera_profile = definition.camera_profile
	return true


func _step_validate_dependencies() -> bool:
	var providers: Dictionary = {}
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.DISABLED or instance.spec == null:
			continue
		for capability: StringName in instance.spec.provides:
			if not providers.has(capability):
				providers[capability] = []
			(providers[capability] as Array).append(instance)

	var wrote_channels: Dictionary = {}
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.DISABLED or instance.spec == null:
			continue
		for channel: StringName in instance.spec.provides_channels:
			wrote_channels[channel] = true

	var ok := true
	for instance: VehicleModuleInstance in modules:
		if instance.spec == null:
			continue
		if instance.state == VehicleModuleInstance.State.DISABLED:
			# A disabled module may still be REQUIRED by an enabled one: that is a
			# configuration error, and saying so is the whole point of recording
			# disabled slots instead of dropping them.
			for capability: StringName in instance.spec.provides:
				if providers.has(capability):
					continue
				if _is_needed_by_enabled(capability):
					_diag("ERROR", "ASSEMBLY_DEPENDENCY_DISABLED", String(instance.instance_id),
							"module '%s' is disabled but its capability '%s' is required by an enabled module" % [
								String(instance.instance_id), String(capability)])
					ok = false
			continue

		for capability: StringName in instance.spec.requires:
			if VehicleCapabilities.is_ambient(capability):
				continue
			if not providers.has(capability):
				_diag("ERROR", "ASSEMBLY_DEPENDENCY_MISSING", String(instance.instance_id),
						"module '%s' requires capability '%s' but no enabled provider was found" % [
							String(instance.instance_id), String(capability)])
				ok = false
		if not instance.spec.requires_any.is_empty():
			var satisfied := false
			for candidate: StringName in instance.spec.requires_any:
				if VehicleCapabilities.is_ambient(candidate) or providers.has(candidate):
					satisfied = true
					break
			if not satisfied:
				_diag("ERROR", "ASSEMBLY_DEPENDENCY_ANY_MISSING", String(instance.instance_id),
						"module '%s' requires at least one of [%s] but none is provided" % [
							String(instance.instance_id),
							VehicleCapabilities.name_of_list(instance.spec.requires_any)])
				ok = false
		for conflict: StringName in instance.spec.conflicts:
			if providers.has(conflict):
				_diag("ERROR", "ASSEMBLY_CONFLICT", String(instance.instance_id),
						"module '%s' conflicts with capability '%s', which is provided by another module" % [
							String(instance.instance_id), String(conflict)])
				ok = false
		for channel: StringName in instance.spec.requires_channels:
			if not wrote_channels.has(channel):
				_diag("ERROR", "ASSEMBLY_CHANNEL_UNPROVIDED", String(instance.instance_id),
						"module '%s' reads channel '%s' but no enabled module writes it" % [
							String(instance.instance_id), String(channel)])
				ok = false
		for capability: StringName in instance.spec.provides:
			var list: Array = providers.get(capability, [])
			if list.size() > 1:
				_diag("WARNING", "ASSEMBLY_CAPABILITY_MULTI_PROVIDER", String(capability),
						"capability '%s' is provided by %d modules (%s); legitimate for multi-rotor layouts, ambiguous otherwise" % [
							String(capability), list.size(), _ids_of(list)])
		for capability: StringName in instance.spec.requires:
			if not VehicleCapabilities.is_ambient(capability) \
					and not VehicleCapabilities.is_known(capability):
				_diag("WARNING", "ASSEMBLY_CAP_UNKNOWN", String(capability),
						"module '%s' requires capability '%s', which is not in VehicleCapabilities" % [
							String(instance.instance_id), String(capability)])
		for capability: StringName in instance.spec.requires_any:
			if not VehicleCapabilities.is_ambient(capability) \
					and not VehicleCapabilities.is_known(capability):
				_diag("WARNING", "ASSEMBLY_CAP_UNKNOWN", String(capability),
						"module '%s' accepts capability '%s', which is not in VehicleCapabilities" % [
							String(instance.instance_id), String(capability)])

	if ok and _has_requirement_cycle(providers):
		_diag("ERROR", "ASSEMBLY_DEPENDENCY_CYCLE", "",
				"module dependency graph contains a cycle")
		ok = false
	return ok


func _step_activate() -> bool:
	_hand_capability_providers()
	var ok := true
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.DISABLED:
			continue
		if instance.node == null:
			continue
		_apply_module_config(instance)
		if instance.node.has_method("module_initialize"):
			var initialized: Variant = instance.node.call("module_initialize",
					instance.spec, definition, _motion_state, _command, _accumulator)
			instance.initialize_count += 1
			if initialized is bool and not bool(initialized):
				instance.add_error("ASSEMBLY_INIT_FAILED",
						"module '%s' module_initialize() returned false" % String(instance.instance_id))
				_merge_errors(instance)
				ok = false
				continue
		instance.mark(VehicleModuleInstance.State.INITIALIZED)
		if instance.node.has_method("module_activate"):
			instance.node.call("module_activate")
		instance.mark(VehicleModuleInstance.State.ACTIVE)
	return ok


## Phase 2D (2D-01 "module independent configuration"): a slot may carry its own
## config, so two instances of the SAME spec can be configured differently - which
## a shared VehicleModuleSpec cannot express (specs are static and shareable).
func _apply_module_config(instance: VehicleModuleInstance) -> void:
	if instance.config == null or instance.node == null:
		return
	if instance.node.has_method("module_configure"):
		instance.node.call("module_configure", instance.config)
		return
	if "module_config" in instance.node:
		instance.node.set("module_config", instance.config)


## Phase 2D: capability providers are resolved ONCE here and handed to the modules
## that asked for them, instead of having each module walk the tree or talk to a
## global registry. A module opts in by implementing
## `module_bind_providers(providers: Dictionary)`; the dictionary maps a capability
## to the node that provides it (first enabled provider wins - a capability with
## more than one provider already raised ASSEMBLY_CAPABILITY_MULTI_PROVIDER).
func _hand_capability_providers() -> void:
	var providers := {}
	for instance: VehicleModuleInstance in modules:
		# BOUND, not INITIALIZED: the handoff happens before initialisation, so
		# is_usable() (which requires INITIALIZED/ACTIVE) would hand out nothing.
		if not _is_bindable(instance) or instance.spec == null:
			continue
		for capability: StringName in instance.spec.provides:
			if not providers.has(capability):
				providers[capability] = instance.node
	for instance: VehicleModuleInstance in modules:
		if not _is_bindable(instance):
			continue
		if instance.node.has_method("module_bind_providers"):
			instance.node.call("module_bind_providers", providers)


func _is_bindable(instance: VehicleModuleInstance) -> bool:
	if instance == null or instance.node == null:
		return false
	return instance.state != VehicleModuleInstance.State.DISABLED \
			and instance.state != VehicleModuleInstance.State.DESTROYED \
			and instance.state != VehicleModuleInstance.State.SHUTDOWN


# ------------------------------------------------------------ frame bridge

## Explicit per-step bridge for a host runtime that has no body script of its
## own (the second configuration). The MH-6 does NOT use this: its own
## `_physics_process` / `_integrate_forces` order stays authoritative.
func step_modules(dt: float) -> int:
	if not is_ready():
		return 0
	var stepped := 0
	for instance: VehicleModuleInstance in modules:
		if instance.state != VehicleModuleInstance.State.ACTIVE or instance.node == null:
			continue
		if instance.node.has_method("step_module"):
			instance.node.call("step_module", dt)
			stepped += 1
	step_calls += 1
	return stepped


# ---------------------------------------------------------------- teardown

## Ordered shutdown. Safe to call on a failed assembly (it then only clears what
## is left). After teardown the same assembly object may be built again.
func teardown() -> void:
	# Same ordering rule as _fail_attempt, plus the FIX-03 body restore: an
	# assembly that applied a profile owns the undo, whether it failed or simply
	# leaves. Without this, teardown would zero the modules but leave the body
	# carrying the profile's mass/damping forever.
	_stop_modules()
	_shutdown_modules()
	_remove_owned_module_nodes()
	_remove_owned_collision_nodes()
	_restore_body_snapshot()
	_clear_instances()
	_initialized = false
	state = State.UNINITIALIZED
	teardown_count += 1


func rollback() -> void:
	_stop_modules()
	_shutdown_modules()
	_remove_owned_module_nodes()
	_remove_owned_collision_nodes()
	_restore_body_snapshot()
	_clear_instances()
	_initialized = false
	if state != State.FAILED:
		state = State.UNINITIALIZED


## Marks live modules DISABLED before anything is freed. A module that is still
## ACTIVE while its node is being removed is the pattern that produces dangling
## per-frame contributions.
func _stop_modules() -> void:
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.ACTIVE:
			instance.mark(VehicleModuleInstance.State.DISABLED)


func _shutdown_modules() -> void:
	for instance: VehicleModuleInstance in modules:
		# DISABLED is not "already shut down": _stop_modules() moves ACTIVE to
		# DISABLED right before this runs, so skipping DISABLED here would mean a
		# teardown never calls shutdown_module() at all — the module would leak its
		# own resources while the assembly reports a clean exit.
		if instance.state == VehicleModuleInstance.State.SHUTDOWN \
				or instance.state == VehicleModuleInstance.State.DESTROYED:
			continue
		if instance.node != null and is_instance_valid(instance.node) \
				and instance.node.has_method("shutdown_module"):
			instance.node.call("shutdown_module")
		instance.mark(VehicleModuleInstance.State.SHUTDOWN)


func _clear_instances() -> void:
	modules.clear()
	_by_id.clear()


## Removes only nodes this assembly CREATED. Host-owned nodes stay exactly where
## they were: freeing a scene node that the airframe still references would turn
## a failed build into a broken vehicle.
func _remove_owned_module_nodes() -> void:
	for instance: VehicleModuleInstance in modules:
		if instance.node == null or instance.external:
			continue
		if not is_instance_valid(instance.node):
			continue
		var parent := instance.node.get_parent()
		if parent != null:
			parent.remove_child(instance.node)
		instance.node.queue_free()
		instance.mark(VehicleModuleInstance.State.DESTROYED)
	_initialized = false


func _fail_attempt(reason: String) -> bool:
	last_error = reason
	# FIX-03 transactional order (stopping before free keeps module nodes alive
	# while their shutdown hook runs):
	#   STOP -> SHUTDOWN -> REMOVE OWNED NODES -> RESTORE BODY -> CLEAR -> FAILED
	_stop_modules()
	_shutdown_modules()
	_remove_owned_module_nodes()
	_remove_owned_collision_nodes()
	_restore_body_snapshot()
	_clear_instances()
	_initialized = false
	state = State.FAILED
	return false


# -------------------------------------------------------------- accessors

func instance_of(module_id: StringName) -> VehicleModuleInstance:
	return _by_id.get(module_id, null)


func module_node_of(module_id: StringName) -> Node:
	var instance := instance_of(module_id)
	return instance.node if instance != null else null


func active_modules() -> Array[VehicleModuleInstance]:
	var out: Array[VehicleModuleInstance] = []
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.ACTIVE:
			out.append(instance)
	return out


func module_count() -> int:
	return modules.size()


func capabilities() -> Array[StringName]:
	var out: Array[StringName] = []
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.DISABLED or instance.spec == null:
			continue
		for capability: StringName in instance.spec.provides:
			if not out.has(capability):
				out.append(capability)
	return out


func has_capability(capability: StringName) -> bool:
	return capabilities().has(capability)


func has_errors() -> bool:
	for diagnostic: Dictionary in diagnostics:
		if String(diagnostic.get("severity", "")) == "ERROR":
			return true
	return false


func error_codes() -> PackedStringArray:
	var out := PackedStringArray()
	for diagnostic: Dictionary in diagnostics:
		if String(diagnostic.get("severity", "")) == "ERROR":
			out.append(String(diagnostic.get("code", "")))
	return out


func report_lines() -> PackedStringArray:
	var lines := PackedStringArray()
	lines.append("ASSEMBLY vehicle=%s state=%s attempt=%d created=%d bound=%d shapes=%d profiles=%d" % [
		String(definition.vehicle_id) if definition != null else "<none>",
		state_name(), attempt, created_count, bound_count,
		collision_shapes_created, profiles_applied])
	for instance: VehicleModuleInstance in modules:
		lines.append("  " + instance.describe())
	for diagnostic: Dictionary in diagnostics:
		lines.append("  [%s] %s %s: %s" % [
			String(diagnostic.get("severity", "?")),
			String(diagnostic.get("code", "?")),
			String(diagnostic.get("subject", "")),
			String(diagnostic.get("message", ""))])
	return lines


func describe() -> String:
	var parts := PackedStringArray()
	for line: String in report_lines():
		parts.append(line)
	return "\n".join(parts)


# ---------------------------------------------------------------- helpers

func _ordered_slots(slots: Array[VehicleModuleInstanceSpec]) -> Array[VehicleModuleInstanceSpec]:
	var indexed: Array = []
	for i: int in slots.size():
		indexed.append({"index": i, "slot": slots[i]})
	indexed.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		var oa: int = (a["slot"] as VehicleModuleInstanceSpec).init_order if a["slot"] != null else 0
		var ob: int = (b["slot"] as VehicleModuleInstanceSpec).init_order if b["slot"] != null else 0
		if oa != ob:
			return oa < ob
		return int(a["index"]) < int(b["index"]))
	var out: Array[VehicleModuleInstanceSpec] = []
	for entry: Dictionary in indexed:
		out.append(entry["slot"])
	return out


func _add_instance(instance: VehicleModuleInstance) -> void:
	modules.append(instance)
	_by_id[instance.instance_id] = instance


func _merge_errors(instance: VehicleModuleInstance) -> void:
	for error: Dictionary in instance.errors:
		diagnostics.append(error)
	instance.errors.clear()


func _diag(severity: String, code: String, subject: String, message: String) -> void:
	var text := message
	if severity == "ERROR" and not message.begins_with("ASSEMBLY_ERROR:"):
		text = "ASSEMBLY_ERROR: " + message
	diagnostics.append({"severity": severity, "code": code,
			"subject": subject, "message": text})


func _ids_of(list: Array) -> String:
	var parts := PackedStringArray()
	for item: Variant in list:
		if item is VehicleModuleInstance:
			parts.append(String((item as VehicleModuleInstance).instance_id))
	return ", ".join(parts)


func _node_name_for(module_id: StringName) -> String:
	return String(module_id).replace(".", "_")


func _is_needed_by_enabled(capability: StringName) -> bool:
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.DISABLED or instance.spec == null:
			continue
		if instance.spec.requires.has(capability):
			return true
	return false


func _has_requirement_cycle(providers: Dictionary) -> bool:
	# Depth-first over module -> first provider edges. "First" keeps the walk
	# deterministic; a cycle through a second provider is still found by the
	# later walk over that provider.
	var edges: Dictionary = {}
	for instance: VehicleModuleInstance in modules:
		if instance.state == VehicleModuleInstance.State.DISABLED or instance.spec == null:
			continue
		var targets: Array = []
		for capability: StringName in instance.spec.requires:
			for provider: Variant in providers.get(capability, []):
				if provider is VehicleModuleInstance and provider != instance:
					targets.append((provider as VehicleModuleInstance).instance_id)
		edges[instance.instance_id] = targets
	var visiting: Dictionary = {}
	var done: Dictionary = {}

	var stack: Array = []
	for start: Variant in edges.keys():
		if done.has(start):
			continue
		stack.append([start, 0])
		while not stack.is_empty():
			var frame: Array = stack[-1]
			var node_id := StringName(frame[0])
			var child_index: int = frame[1]
			if child_index == 0:
				if visiting.has(node_id):
					return true
				visiting[node_id] = true
			var children: Array = edges.get(node_id, [])
			if child_index >= children.size():
				visiting.erase(node_id)
				done[node_id] = true
				stack.pop_back()
				continue
			frame[1] = child_index + 1
			var child := StringName(children[child_index])
			if visiting.has(child):
				return true
			if not done.has(child):
				stack.append([child, 0])
	return false


func _apply_collision() -> int:
	var profile := definition.collision_profile
	if profile == null:
		_diag("ERROR", "ASSEMBLY_NO_COLLISION", body_owner.name,
				"definition has no collision profile")
		return -1
	# FIX-04: proxy_scene was declared by the resource but silently ignored by the
	# assembly, so a vehicle could declare collision geometry and get none. It is
	# now the authoritative form when present.
	if profile.proxy_scene != null:
		if not profile.shapes.is_empty():
			_diag("WARNING", "ASSEMBLY_PROXY_SUPERSEDES_SHAPES", String(profile.collision_id),
					"collision profile declares both proxy_scene (%d shapes ignored) and primitive shapes; proxy wins" % profile.shapes.size())
		var authored_proxy := _count_collision_shapes(body_owner)
		if authored_proxy > 0:
			# Declaring a proxy on a body that already ships colliders is legal but
			# usually a mistake — it doubles the collider. Say so instead of guessing.
			_diag("WARNING", "ASSEMBLY_PROXY_WITH_AUTHORED_COLLISION", body_owner.name,
					"body already has %d authored collision shapes; the proxy adds %s more" % [
						authored_proxy, "its own"])
		return _apply_proxy_scene(profile)
	if profile.shapes.is_empty():
		# Nothing to author. Colliders may still exist in the airframe (MH-6 has
		# 18 of them), and a vehicle with no collider at all is a real defect.
		var authored := _count_collision_shapes(body_owner)
		if authored > 0:
			_diag("INFO", "ASSEMBLY_COLLISION_AUTHORED", body_owner.name,
					"profile declares no shapes; using the %d authored by the airframe" % authored)
		else:
			_diag("ERROR", "ASSEMBLY_NO_COLLISION", body_owner.name,
					"no collision shapes in the profile and none authored on the body")
			return -1
		return 0
	var existing := _count_collision_shapes(body_owner)
	if existing > 0:
		_diag("INFO", "ASSEMBLY_COLLISION_AUTHORED", body_owner.name,
				"body has %d authored collision shapes; profile shapes are not applied" % existing)
		return 0
	if profile.shapes.size() != profile.transforms.size():
		_diag("ERROR", "ASSEMBLY_COLLISION_MISMATCH", String(profile.collision_id),
				"collision profile has %d shapes but %d transforms" % [
					profile.shapes.size(), profile.transforms.size()])
		return 0
	var created := 0
	for i: int in profile.shapes.size():
		var shape := profile.shapes[i]
		if shape == null:
			continue
		var node := CollisionShape3D.new()
		node.shape = shape
		node.transform = profile.transforms[i]
		node.name = "AssemblyCollision%d" % i
		node.set_meta(&"assembly_owned", true)
		body_owner.add_child(node)
		_owned_collision_nodes.append(node)
		created += 1
	return created


## Instantiates the profile's proxy scene as a child of the body. The scene is
## authored in BODY space (like the primitive `transforms`), so the instance is
## added with an identity transform; per-node transforms inside it are honoured
## and validated.
func _apply_proxy_scene(profile: CollisionProfile) -> int:
	if _proxy_instance != null and is_instance_valid(_proxy_instance):
		_diag("ERROR", "ASSEMBLY_PROXY_DUPLICATE", String(profile.collision_id),
				"a proxy scene was already instantiated for this attempt")
		return -1
	var instance: Node = profile.proxy_scene.instantiate()
	if instance == null:
		_diag("ERROR", "ASSEMBLY_PROXY_INSTANTIATE_FAILED", String(profile.collision_id),
				"proxy_scene '%s' could not be instantiated" % profile.proxy_scene.resource_path)
		return -1
	if instance is RigidBody3D:
		_diag("ERROR", "ASSEMBLY_PROXY_IS_RIGID_BODY", instance.name,
				"proxy scene root is a RigidBody3D; a vehicle owns exactly one body")
		instance.free()
		return -1
	# A legal Node3D root is not enough: a nested RigidBody3D would become a second
	# physics authority inside the vehicle, which is the one invariant the whole
	# force-ownership design rests on. The single-body check in _step_body() only
	# looks at the body's existing subtree, so a proxy added afterwards would slip
	# past it — hence the recursive check here, on the instance, before it is added.
	var nested_bodies := _collect_rigid_bodies(instance)
	if not nested_bodies.is_empty():
		var first_body: Node = nested_bodies[0]
		_diag("ERROR", "ASSEMBLY_PROXY_NESTED_RIGID_BODY", first_body.name,
				"proxy scene contains %d nested RigidBody3D (%s); only the vehicle body may be a physics body"
				% [nested_bodies.size(), _node_path_in(first_body, instance)])
		instance.free()
		return -1
	# L1: a proxy can also smuggle in a StaticBody3D, CharacterBody3D or Area3D. The
	# Ka-58 art does exactly that — its `BODY-colonly` helper imports as
	# StaticBody3D — and none of those are caught by the RigidBody3D check. A static
	# body under a moving vehicle would be a second physics authority; an Area3D
	# would add phantom overlaps. Reject every other CollisionObject3D.
	var other_physics := _collect_collision_objects(instance, true)
	if not other_physics.is_empty():
		var first_physics: Node = other_physics[0]
		_diag("ERROR", "ASSEMBLY_PROXY_NESTED_PHYSICS_OBJECT", first_physics.name,
				"proxy scene contains %d non-body physics object(s); first is %s (%s). Only CollisionShape3D/CollisionPolygon3D may appear in a proxy"
				% [other_physics.size(), _node_path_in(first_physics, instance),
					first_physics.get_class()])
		instance.free()
		return -1
	if not (instance is Node3D):
		_diag("ERROR", "ASSEMBLY_PROXY_NOT_NODE3D", instance.name,
				"proxy scene root must be a Node3D, got %s" % instance.get_class())
		instance.free()
		return -1
	# The proxy is authored in BODY space: the root must contribute no transform of
	# its own. Enforcing it (rather than only documenting it) matters because an
	# exporter can leave a rotation/offset/scale on the root, which would silently
	# move every collider of the vehicle.
	var root_3d := instance as Node3D
	if not root_3d.transform.is_equal_approx(Transform3D.IDENTITY):
		_diag("INFO", "ASSEMBLY_PROXY_ROOT_TRANSFORM_RESET", instance.name,
				"proxy root transform %s was reset to identity (proxy scenes are authored in body space)" % str(root_3d.transform))
		root_3d.transform = Transform3D.IDENTITY
	var collision_nodes := _collect_collision_nodes(instance)
	if collision_nodes.is_empty():
		_diag("ERROR", "ASSEMBLY_PROXY_NO_COLLISION", instance.name,
				"proxy scene contains no CollisionShape3D/CollisionPolygon3D")
		instance.free()
		return -1
	# Validate the transform the physics server will actually see, i.e. the
	# accumulated body-space transform, not just each node's local one. A nested
	# rotation or a scaled parent is invisible to a local-only check.
	for node: Node in collision_nodes:
		var xform := _proxy_space_transform(node, instance)
		if not xform.origin.is_finite() or not xform.basis.is_finite():
			_diag("ERROR", "ASSEMBLY_PROXY_BAD_TRANSFORM", node.name,
					"collision node '%s' has a non-finite body-space transform" % node.name)
			instance.free()
			return -1
		var scale := xform.basis.get_scale()
		if scale.x <= 0.0 or scale.y <= 0.0 or scale.z <= 0.0:
			_diag("ERROR", "ASSEMBLY_PROXY_BAD_TRANSFORM", node.name,
					"collision node '%s' has a non-positive body-space scale %s" % [node.name, str(scale)])
			instance.free()
			return -1
	instance.set_meta(&"assembly_owned", true)
	instance.name = "AssemblyCollisionProxy"
	body_owner.add_child(instance)
	_proxy_instance = instance
	_owned_collision_nodes.append(instance)
	_diag("INFO", "ASSEMBLY_PROXY_INSTANTIATED", String(profile.collision_id),
			"proxy scene added with %d collision nodes" % collision_nodes.size())
	return collision_nodes.size()


func _collect_collision_nodes(node: Node) -> Array[Node]:
	var out: Array[Node] = []
	if node is CollisionShape3D or node is CollisionPolygon3D:
		out.append(node)
	for child: Node in node.get_children():
		out.append_array(_collect_collision_nodes(child))
	return out


## Removes only what this assembly created. The airframe's own colliders are
## never in `_owned_collision_nodes`, so a failed build cannot strip a vehicle's
## authored collision.
func _remove_owned_collision_nodes() -> int:
	var removed := 0
	for node: Node in _owned_collision_nodes:
		if node == null or not is_instance_valid(node):
			continue
		var parent := node.get_parent()
		if parent != null:
			parent.remove_child(node)
		node.queue_free()
		removed += 1
	_owned_collision_nodes.clear()
	_proxy_instance = null
	collision_shapes_created = 0
	return removed


## The transform a collision node actually contributes, accumulated from the
## proxy root down (the root itself is forced to identity, so this is body space).
func _proxy_space_transform(node: Node, root: Node) -> Transform3D:
	var xform := Transform3D.IDENTITY
	var cursor: Node = node
	while cursor != null and cursor != root:
		if cursor is Node3D:
			xform = (cursor as Node3D).transform * xform
		cursor = cursor.get_parent()
	return xform


## Path of `node` relative to `root`, for diagnostics that must name WHICH nested
## node is the offender (a proxy can hold many children).
func _node_path_in(node: Node, root: Node) -> String:
	var parts: Array[String] = []
	var cursor: Node = node
	while cursor != null and cursor != root:
		parts.push_front(String(cursor.name))
		cursor = cursor.get_parent()
	return "/".join(PackedStringArray(parts)) if parts.size() > 0 else String(node.name)


## Counts every collider form the assembly recognises. It MUST use the same
## predicate as _collect_collision_nodes(); counting only CollisionShape3D while
## collecting polygons made "the airframe already has collision" disagree with
## "the proxy has collision", which is how duplicate or missing colliders slip in.
func _count_collision_shapes(node: Node) -> int:
	return _collect_collision_nodes(node).size()


func _collect_rigid_bodies(node: Node) -> Array[Node]:
	var out: Array[Node] = []
	if node is RigidBody3D:
		out.append(node)
	for child: Node in node.get_children():
		out.append_array(_collect_rigid_bodies(child))
	return out


## Any CollisionObject3D (RigidBody3D, StaticBody3D, CharacterBody3D, Area3D).
## With `skip_rigid = true` the rigid bodies are left out, so the two checks do not
## report the same node twice.
func _collect_collision_objects(node: Node, skip_rigid: bool = false) -> Array[Node]:
	var out: Array[Node] = []
	if node is CollisionObject3D and not (skip_rigid and node is RigidBody3D):
		out.append(node)
	for child: Node in node.get_children():
		out.append_array(_collect_collision_objects(child, skip_rigid))
	return out


func _collect_nodes(node: Node) -> Array[Node]:
	var out: Array[Node] = [node]
	for child: Node in node.get_children():
		out.append_array(_collect_nodes(child))
	return out


func _is_descendant_of(node: Node, ancestor: Node) -> bool:
	var current := node.get_parent()
	while current != null:
		if current == ancestor:
			return true
		current = current.get_parent()
	return false


## Attachment targets resolve in two forms:
##   * "anchor.*"  -> a VisualRigMap semantic (node / bone / transform binding);
##   * anything else -> a body-relative NodePath.
## Both come back in BODY-LOCAL space so a module never has to know how the
## artist modelled the mount.
func _resolve_attachment(p_definition: VehicleDefinition,
		body: Node3D,
		p_visual_root: Node,
		target: StringName,
		resolver: RigAnchorResolver) -> Dictionary:
	var text := String(target)
	if text.begins_with("anchor."):
		if p_definition.visual_rig_map == null:
			return {"ok": false, "error": "definition has no visual_rig_map to resolve '%s'" % text}
		resolver.configure(p_definition.visual_rig_map, body)
		resolver.set_visual_root(p_visual_root)
		var resolved := resolver.resolve(StringName(text))
		return resolved
	var anchor_node := body.get_node_or_null(NodePath(text)) as Node3D
	if anchor_node == null:
		return {"ok": false, "error": "body has no Node3D at '%s'" % text}
	var body_inv := body.global_transform.affine_inverse()
	return {"ok": true, "kind": &"node", "node": anchor_node,
			"transform": body_inv * anchor_node.global_transform, "error": ""}
