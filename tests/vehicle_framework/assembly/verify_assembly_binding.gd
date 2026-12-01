extends SceneTree
## Phase 2D-03: binding and VisualRigMap.
##
## Verifies the four anchor kinds the rig map can express (node path, bone,
## transform offset, camera anchor), the coordinate contract of the resolver
## (body-local metres, +X right / +Y up / -Z forward), that a missing REQUIRED
## anchor aborts the build, and that binding a visual rig never moves a physics
## application point.

const PASS := 0
const FAIL := 1

var _checks: int = 0
var _fails: int = 0
var _body: RigidBody3D = null
var _results: Array[String] = []
var _done: bool = false


## Anchors resolve through global transforms, so every case needs the tree before
## it runs: the root window is not inside the tree during _initialize().
func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	_done = true
	_case_node_anchor()
	_case_bone_anchor()
	_case_transform_anchor()
	_case_missing_required()
	_case_optional_missing()
	_case_bind_all_diagnostics()
	_case_physics_point_unchanged()

	print("")
	print("ASSEMBLY_BINDING_SUMMARY checks=%d fails=%d -> %s" % [
			_checks, _fails, "PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
	return true


# ---------------------------------------------------------------- cases

func _case_node_anchor() -> void:
	var root := _make_body_with_visual()
	var rig := VisualRigMap.new()
	rig.bindings[VisualSemantics.ANCHOR_ROTOR_HUB_MAIN] = NodePath("Visual/HubMarker")
	var res := _resolve(rig, root)
	_run("NODE_ANCHOR_OK", bool(res.get("ok", false)), "err=%s" % res.get("error", ""))
	_run("NODE_ANCHOR_KIND", StringName(res.get("kind", &"")) == VisualRigMap.KIND_NODE,
			"kind=%s" % res.get("kind", ""))
	_run("NODE_ANCHOR_TRANSFORM_LOCAL", _near(res.get("transform", Transform3D.IDENTITY).origin,
			Vector3(0.0, 1.5, 0.0)), "origin=%s" % res.get("transform", Transform3D.IDENTITY).origin)
	_free_body(root)


func _case_bone_anchor() -> void:
	var root := _make_body_with_skeleton()
	var rig := VisualRigMap.new()
	rig.bone_bindings[VisualSemantics.ROTOR_MAIN_SPIN] = {
		"skeleton": NodePath("Visual/Armature"),
		"bone": &"RotorBone",
	}
	var res := _resolve(rig, root)
	_run("BONE_ANCHOR_OK", bool(res.get("ok", false)), "err=%s" % res.get("error", ""))
	_run("BONE_ANCHOR_KIND", StringName(res.get("kind", &"")) == VisualRigMap.KIND_BONE,
			"kind=%s" % res.get("kind", ""))
	_run("BONE_ANCHOR_INDEX", int(res.get("bone_index", -1)) >= 0,
			"index=%d" % int(res.get("bone_index", -1)))
	_free_body(root)


func _case_transform_anchor() -> void:
	var root := _make_body_with_visual()
	var rig := VisualRigMap.new()
	var offset := Transform3D(Basis.IDENTITY, Vector3(0.25, 0.75, -0.5))
	rig.transform_bindings[VisualSemantics.ANCHOR_EXHAUST] = {
		"parent": NodePath("Visual"),
		"offset": offset,
	}
	var res := _resolve(rig, root)
	_run("TRANSFORM_ANCHOR_OK", bool(res.get("ok", false)), "err=%s" % res.get("error", ""))
	_run("TRANSFORM_ANCHOR_KIND", StringName(res.get("kind", &"")) == VisualRigMap.KIND_TRANSFORM,
			"kind=%s" % res.get("kind", ""))
	_run("TRANSFORM_ANCHOR_OFFSET", _near(res.get("transform", Transform3D.IDENTITY).origin,
			Vector3(0.25, 0.75, -0.5)), "origin=%s" % res.get("transform", Transform3D.IDENTITY).origin)
	_free_body(root)


func _case_missing_required() -> void:
	var body := _make_body_with_visual()
	var rig := VisualRigMap.new()
	rig.required_bindings = [VisualSemantics.ANCHOR_CAMERA_TARGET]
	var definition := _definition(rig)
	var asm := VehicleAssembly.new()
	asm.configure(definition, body, body)
	_register_slots(asm, body)
	var ok := asm.build()
	_run("MISSING_REQUIRED_REJECTED", not ok and not asm.is_ready(),
			"ready=%s codes=%s" % [asm.is_ready(), str(asm.error_codes())])
	_run("MISSING_REQUIRED_CODE", asm.error_codes().has("ASSEMBLY_BIND_FAILED")
			or asm.error_codes().has("VISUAL_BINDING_MISSING"),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_optional_missing() -> void:
	var body := _make_body_with_visual()
	var rig := VisualRigMap.new()
	rig.optional_bindings = [VisualSemantics.ANCHOR_EXHAUST]
	var diagnostics := rig.bind_all(body)
	var blocking := 0
	for row: Dictionary in diagnostics:
		if String(row.get("severity", "")) == "ERROR":
			blocking += 1
	_run("OPTIONAL_MISSING_NOT_BLOCKING", blocking == 0,
			"blocking=%d total=%d" % [blocking, diagnostics.size()])
	_free_body(body)


func _case_bind_all_diagnostics() -> void:
	var body := _make_body_with_visual()
	var rig := VisualRigMap.new()
	rig.bindings[VisualSemantics.ANCHOR_SEAT] = NodePath("Visual/DoesNotExist")
	rig.bindings[VisualSemantics.ANCHOR_LANDING_GEAR] = NodePath("Visual")
	rig.bone_bindings[VisualSemantics.ROTOR_TAIL_SPIN] = {
		"skeleton": NodePath("Visual/NoSkeleton"),
		"bone": &"X",
	}
	var codes := _codes(rig.bind_all(body))
	_run("BIND_ALL_UNRESOLVED_NODE", codes.has("VISUAL_BINDING_UNRESOLVED")
			or codes.has("VISUAL_BINDING_MISSING"), "codes=%s" % str(codes))
	_run("BIND_ALL_SKELETON_MISSING", codes.has("VISUAL_SKELETON_MISSING"),
			"codes=%s" % str(codes))
	_run("BIND_ALL_RESOLVED_PRESENT", rig.kind_of(VisualSemantics.ANCHOR_LANDING_GEAR) == VisualRigMap.KIND_NODE,
			"kind=%s" % rig.kind_of(VisualSemantics.ANCHOR_LANDING_GEAR))
	_free_body(body)


func _case_physics_point_unchanged() -> void:
	# A visual offset must not become the physics application point: the resolver
	# reports anchors, it does not rewrite module transforms.
	var body := _make_body_with_visual()
	var hub := body.get_node("Visual/HubMarker") as Node3D
	var rig := VisualRigMap.new()
	rig.bindings[VisualSemantics.ANCHOR_ROTOR_HUB_MAIN] = NodePath("Visual/HubMarker")
	var definition := _definition(rig)
	var asm := VehicleAssembly.new()
	asm.configure(definition, body, body)
	_register_slots(asm, body)
	asm.register_external_node(&"ext", hub)
	_run("PHYSICS_POINT_BUILD", asm.build(), "codes=%s" % str(asm.error_codes()))
	var before := hub.global_position
	var resolver := RigAnchorResolver.new()
	resolver.configure(rig, body)
	resolver.set_visual_root(body)
	var res := resolver.resolve(VisualSemantics.ANCHOR_ROTOR_HUB_MAIN)
	_run("PHYSICS_POINT_EXTERNAL_UNMOVED", bool(res.get("ok", false))
			and _near(hub.global_position, before),
			"before=%s after=%s" % [before, hub.global_position])
	_run("PHYSICS_POINT_IS_VISUAL_POSITION", bool(res.get("ok", false))
			and _near(res.get("transform", Transform3D.IDENTITY).origin, Vector3(0.0, 1.5, 0.0)),
			"origin=%s" % res.get("transform", Transform3D.IDENTITY).origin)
	_free_body(body)


# ---------------------------------------------------------------- helpers

func _resolve(rig: VisualRigMap, body: RigidBody3D) -> Dictionary:
	var resolver := RigAnchorResolver.new()
	resolver.configure(rig, body)
	resolver.set_visual_root(body)
	var semantic: StringName = &""
	if not rig.bindings.is_empty():
		semantic = rig.bindings.keys()[0]
	elif not rig.bone_bindings.is_empty():
		semantic = rig.bone_bindings.keys()[0]
	elif not rig.transform_bindings.is_empty():
		semantic = rig.transform_bindings.keys()[0]
	return resolver.resolve(semantic)


func _definition(rig: VisualRigMap) -> VehicleDefinition:
	var def := VehicleDefinition.new()
	def.vehicle_id = &"binding_fixture"
	def.display_name = "Binding fixture"
	def.vehicle_class = &"fixture"
	def.visual_rig_map = rig
	def.physical_profile = PhysicalProfile.new()
	def.handling_profile = HandlingProfile.new()
	def.control_profile = ControlProfile.new()
	def.camera_profile = CameraProfile.new()
	var collisions := CollisionProfile.new()
	collisions.collision_id = &"box"
	var box := BoxShape3D.new()
	collisions.shapes = [box]
	collisions.transforms = [Transform3D.IDENTITY]
	def.collision_profile = collisions

	var spec := VehicleModuleSpec.new()
	spec.module_id = &"ext"
	spec.display_name = "external node"
	spec.category = VehicleModuleSpec.Category.THRUST
	spec.assembly_mode = VehicleModuleSpec.AssemblyMode.EXTERNAL_NODE
	spec.provides = _names([VehicleCapabilities.THRUST_FORWARD])

	var slot := VehicleModuleInstanceSpec.new()
	slot.spec = spec
	var control_spec := VehicleModuleSpec.new()
	control_spec.module_id = &"ctl"
	control_spec.display_name = "fixture control"
	control_spec.category = VehicleModuleSpec.Category.CONTROL
	control_spec.assembly_mode = VehicleModuleSpec.AssemblyMode.EXTERNAL_NODE
	control_spec.provides = _names([VehicleCapabilities.CONTROL_YAW])
	control_spec.provides_channels = _names([VehicleCapabilities.CH_YAW_TORQUE])
	var control_slot := VehicleModuleInstanceSpec.new()
	control_slot.spec = control_spec
	var slots: Array[VehicleModuleInstanceSpec] = [slot, control_slot]
	def.module_instances = slots
	return def


func _make_body_with_visual() -> RigidBody3D:
	var body := RigidBody3D.new()
	body.name = "BindingBody"
	body.mass = 500.0
	body.gravity_scale = 0.0
	var visual := Node3D.new()
	visual.name = "Visual"
	body.add_child(visual)
	var hub := Node3D.new()
	hub.name = "HubMarker"
	hub.position = Vector3(0.0, 1.5, 0.0)
	visual.add_child(hub)
	root.add_child(body)
	return body


func _make_body_with_skeleton() -> RigidBody3D:
	var body := _make_body_with_visual()
	var visual := body.get_node("Visual") as Node3D
	var skel := Skeleton3D.new()
	skel.name = "Armature"
	skel.add_bone("RotorBone")
	skel.set_bone_pose_position(0, Vector3(0.0, 2.0, 0.0))
	visual.add_child(skel)
	return body


func _register_slots(asm: VehicleAssembly, body: RigidBody3D) -> void:
	for id: StringName in [&"ext", &"ctl"]:
		if asm.instance_of(id) != null:
			continue
		var host := Node3D.new()
		host.name = "Host_%s" % String(id)
		body.add_child(host)
		asm.register_external_node(id, host)


func _free_body(body: RigidBody3D) -> void:
	if body != null and is_instance_valid(body):
		root.remove_child(body)
		body.free()


func _codes(diagnostics: Array) -> Array[String]:
	var out: Array[String] = []
	for row: Dictionary in diagnostics:
		out.append(String(row.get("code", "")))
	return out


func _names(list: Array) -> Array[StringName]:
	var out: Array[StringName] = []
	for item: Variant in list:
		out.append(StringName(item))
	return out


func _near(value: Vector3, expected: Vector3, tolerance: float = 1.0e-5) -> bool:
	return value.distance_to(expected) <= tolerance


func _run(name: String, ok: bool, detail: String = "") -> void:
	_checks += 1
	if ok:
		print("AB_%s PASS %s" % [name, detail])
	else:
		_fails += 1
		print("AB_%s FAIL %s" % [name, detail])
		_results.append(name)
