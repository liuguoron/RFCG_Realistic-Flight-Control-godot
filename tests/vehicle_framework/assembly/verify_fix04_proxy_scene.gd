extends SceneTree

## Phase 2D closeout FIX-04 — `CollisionProfile.proxy_scene`.
##
## The field existed since Phase 1 and was never implemented: a vehicle could
## declare a proxy scene and get NO collision at all, silently. The fix applies it,
## validates it, and rejects the shapes that cannot be a proxy.

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _done: bool = false


func _physics_process(_delta: float) -> bool:
	_frame += 1
	if _frame < 2 or _done:
		return _done
	_done = true
	_run_all()
	print("FIX04_SUMMARY checks=%d fails=%d -> %s" % [_checks, _fails,
		"PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
	return true


func _run_all() -> void:
	_case_proxy_applied()
	_case_proxy_supersedes_shapes()
	_case_duplicate_proxy()
	_case_proxy_not_node3d()
	_case_proxy_is_rigid_body()
	_case_proxy_without_collision()
	_case_proxy_empty_scene()
	_case_proxy_bad_transform()
	_case_proxy_with_authored_collision()
	_case_proxy_root_transform_reset()
	_case_proxy_nested_transform()
	_case_proxy_nested_scale_rejected()
	_case_proxy_nested_rigid_body()
	_case_proxy_nested_static_body()
	_case_proxy_nested_character_body()
	_case_proxy_nested_area()
	_case_proxy_deep_nested_static()
	_case_proxy_failure_leaves_body_untouched()
	_case_proxy_plain_nested_shape()
	_case_polygon_authored_collision()
	_case_polygon_proxy()


## A valid proxy is instantiated under the body and counted.
func _case_proxy_applied() -> void:
	var proxy := AssemblyCloseoutFixture.proxy_scene(3)
	var def := _definition(proxy, [])
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var asm := _build(def, node)
	_check("F04_PROXY_ASSEMBLY_READY", asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(asm.error_codes())])
	var inst: Node = node.get_node_or_null("AssemblyCollisionProxy")
	_check("F04_PROXY_INSTANTIATED", inst != null, "proxy node=%s"
			% (inst.name if inst != null else "<missing>"))
	_check("F04_PROXY_SHAPES_COUNTED", asm.collision_shapes_created == 3,
			"collision_shapes_created=%d" % asm.collision_shapes_created)
	_check("F04_PROXY_COLLISION_LIVE", _count_shapes(node) == 3,
			"CollisionShape3D under body=%d" % _count_shapes(node))
	_check("F04_PROXY_IS_BODY_SPACE", inst is Node3D
			and (inst as Node3D).transform.is_equal_approx(Transform3D.IDENTITY),
			"proxy transform=%s" % str((inst as Node3D).transform.origin) if inst is Node3D else "n/a")
	asm.teardown()
	_check("F04_PROXY_REMOVED_ON_TEARDOWN", node.get_node_or_null("AssemblyCollisionProxy") == null,
			"children=%d" % node.get_child_count())
	node.free()


## Declaring both is contradictory; the proxy wins and the shapes are reported.
func _case_proxy_supersedes_shapes() -> void:
	var proxy := AssemblyCloseoutFixture.proxy_scene(2)
	var shapes: Array[Shape3D] = [BoxShape3D.new()]
	var def := _definition(proxy, shapes)
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var asm := _build(def, node)
	_check("F04_PROXY_BEATS_PRIMITIVES", asm.is_ready() and _count_shapes(node) == 2,
			"state=%s shapes=%d" % [asm.state_name(), _count_shapes(node)])
	_check("F04_PROXY_SUPERSEDES_IS_REPORTED",
			_has_diag(asm, "ASSEMBLY_PROXY_SUPERSEDES_SHAPES"), "codes=%s" % str(_codes(asm)))
	asm.teardown()
	node.free()


## A second application in the same attempt is a defect, not a silent overwrite.
func _case_duplicate_proxy() -> void:
	var proxy := AssemblyCloseoutFixture.proxy_scene(1)
	var def := _definition(proxy, [])
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var asm := _build(def, node)
	var count_before := _count_shapes(node)
	asm._apply_collision()
	_check("F04_DUPLICATE_PROXY_REJECTED",
			_has_diag(asm, "ASSEMBLY_PROXY_DUPLICATE"), "codes=%s" % str(_codes(asm)))
	_check("F04_DUPLICATE_PROXY_ADDS_NOTHING", _count_shapes(node) == count_before,
			"shapes before=%d after=%d" % [count_before, _count_shapes(node)])
	asm.teardown()
	node.free()


func _case_proxy_not_node3d() -> void:
	var root := Node.new()
	root.name = "NotSpatial"
	var shape := CollisionShape3D.new()
	shape.shape = BoxShape3D.new()
	root.add_child(shape)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	_expect_proxy_failure("F04_PROXY_NOT_NODE3D_REJECTED", proxy, [],
			"ASSEMBLY_PROXY_NOT_NODE3D")


func _case_proxy_is_rigid_body() -> void:
	# A second RigidBody3D inside a vehicle would be a second physics authority.
	var root := RigidBody3D.new()
	root.name = "SecondBody"
	var shape := CollisionShape3D.new()
	shape.shape = BoxShape3D.new()
	root.add_child(shape)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	_expect_proxy_failure("F04_PROXY_IS_RIGID_BODY_REJECTED", proxy, [],
			"ASSEMBLY_PROXY_IS_RIGID_BODY")


func _case_proxy_without_collision() -> void:
	var proxy := AssemblyCloseoutFixture.proxy_scene(0, false)
	_expect_proxy_failure("F04_PROXY_WITHOUT_COLLISION_REJECTED", proxy, [],
			"ASSEMBLY_PROXY_NO_COLLISION")


func _case_proxy_empty_scene() -> void:
	_expect_proxy_failure("F04_PROXY_INSTANTIATE_FAILED_REPORTED", PackedScene.new(), [],
			"ASSEMBLY_PROXY_INSTANTIATE_FAILED")


func _case_proxy_bad_transform() -> void:
	var root := Node3D.new()
	root.name = "BadProxy"
	var shape := CollisionShape3D.new()
	shape.shape = BoxShape3D.new()
	shape.scale = Vector3(1.0, 0.0, 1.0)
	root.add_child(shape)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	_expect_proxy_failure("F04_PROXY_BAD_TRANSFORM_REJECTED", proxy, [],
			"ASSEMBLY_PROXY_BAD_TRANSFORM")


## A proxy on a body that already ships colliders is legal but suspicious.
func _case_proxy_with_authored_collision() -> void:
	var proxy := AssemblyCloseoutFixture.proxy_scene(1)
	var def := _definition(proxy, [])
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var authored := CollisionShape3D.new()
	authored.name = "AuthoredShape"
	authored.shape = BoxShape3D.new()
	node.add_child(authored)
	var asm := _build(def, node)
	_check("F04_PROXY_ALLOWED_WITH_AUTHORED_COLLISION", asm.is_ready(),
			"state=%s" % asm.state_name())
	_check("F04_PROXY_WITH_AUTHORED_IS_REPORTED",
			_has_diag(asm, "ASSEMBLY_PROXY_WITH_AUTHORED_COLLISION"),
			"codes=%s" % str(_codes(asm)))
	_check("F04_AUTHORED_COLLISION_KEPT", is_instance_valid(authored), "authored valid")
	asm.teardown()
	_check("F04_PROXY_TEARDOWN_KEEPS_AUTHORED", is_instance_valid(authored)
			and get_root().find_child("AuthoredShape", true, false) != null,
			"authored after teardown=%s" % str(is_instance_valid(authored)))
	node.free()


## A proxy root that carries a rotation/offset/scale is reset to identity. The
## scene is authored in body space, so a leftover root transform would displace
## every collider of the vehicle — and a local-only validation would not see it.
func _case_proxy_root_transform_reset() -> void:
	var root := Node3D.new()
	root.name = "OffsetProxy"
	root.transform = Transform3D(Basis(Vector3.UP, deg_to_rad(30.0)).scaled(Vector3(2.0, 2.0, 2.0)),
			Vector3(5.0, 1.0, -3.0))
	var shape := CollisionShape3D.new()
	shape.name = "OffsetShape"
	shape.shape = BoxShape3D.new()
	root.add_child(shape)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	var def := _definition(proxy, [])
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var asm := _build(def, node)
	_check("F04_OFFSET_ROOT_READY", asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(_codes(asm))])
	_check("F04_OFFSET_ROOT_RESET_IS_REPORTED",
			_has_diag(asm, "ASSEMBLY_PROXY_ROOT_TRANSFORM_RESET"), "codes=%s" % str(_codes(asm)))
	var inst := node.get_node_or_null("AssemblyCollisionProxy") as Node3D
	_check("F04_OFFSET_ROOT_IS_IDENTITY",
			inst != null and inst.transform.is_equal_approx(Transform3D.IDENTITY),
			"proxy transform=%s" % (str(inst.transform) if inst != null else "<missing>"))
	var placed := _body_space_transform(inst, "OffsetShape")
	_check("F04_OFFSET_ROOT_KEPT_COLLIDER_AT_ORIGIN",
			placed != null and placed.origin.length() < 1.0e-6,
			"collider body-space origin=%s (root offset 5,1,-3 must not survive)" % (
				str(placed.origin) if placed != null else "<missing>"))
	asm.teardown()
	node.free()


## Nested transforms are honoured, so validation must look at the ACCUMULATED
## body-space transform. A local-only check sees this child at (0,0,-2) while the
## physics server sees it at (-1,0,0).
func _case_proxy_nested_transform() -> void:
	var root := Node3D.new()
	root.name = "NestedProxy"
	var mid := Node3D.new()
	mid.name = "NestedArm"
	mid.transform = Transform3D(Basis(Vector3.UP, deg_to_rad(90.0)), Vector3(1.0, 0.0, 0.0))
	root.add_child(mid)
	var shape := CollisionShape3D.new()
	shape.name = "NestedShape"
	shape.shape = BoxShape3D.new()
	shape.position = Vector3(0.0, 0.0, -2.0)
	mid.add_child(shape)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	var def := _definition(proxy, [])
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var asm := _build(def, node)
	_check("F04_NESTED_PROXY_READY", asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(_codes(asm))])
	var inst := node.get_node_or_null("AssemblyCollisionProxy") as Node3D
	var placed := _body_space_transform(inst, "NestedShape")
	var expected := Vector3(-1.0, 0.0, 0.0)
	_check("F04_NESTED_TRANSFORM_ACCUMULATED",
			placed != null and placed.origin.distance_to(expected) < 1.0e-5,
			"body-space origin=%s expected=%s local=(0,0,-2)" % [
				str(placed.origin) if placed != null else "<missing>", str(expected)])
	asm.teardown()
	node.free()


## The same accumulation applies to scale: a zero-scaled parent collapses the
## collider without the child's own transform being invalid.
func _case_proxy_nested_scale_rejected() -> void:
	var root := Node3D.new()
	root.name = "ScaledProxy"
	var mid := Node3D.new()
	mid.name = "ScaledArm"
	mid.scale = Vector3(1.0, 0.0, 1.0)
	root.add_child(mid)
	var shape := CollisionShape3D.new()
	shape.shape = BoxShape3D.new()
	mid.add_child(shape)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	_expect_proxy_failure("F04_NESTED_SCALE_REJECTED", proxy, [],
			"ASSEMBLY_PROXY_BAD_TRANSFORM")


## A legal Node3D root is not enough. A proxy that CONTAINS a RigidBody3D would be
## a second physics authority inside the vehicle — the one invariant the whole
## force-ownership design rests on. It also slips past the assembly's single-body
## check, which runs before the proxy is added.
func _case_proxy_nested_rigid_body() -> void:
	var root := Node3D.new()
	root.name = "NestedBodyProxy"
	var body := RigidBody3D.new()
	body.name = "ProxyPhysicsBody"
	var shape := CollisionShape3D.new()
	shape.name = "ProxyShape"
	shape.shape = BoxShape3D.new()
	body.add_child(shape)
	root.add_child(body)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	_expect_proxy_failure("F04_PROXY_NESTED_RIGID_BODY_REJECTED", proxy, [],
			"ASSEMBLY_PROXY_NESTED_RIGID_BODY")


## The counterpart: ordinary Node3D nesting with a collider inside must still be
## accepted, so the new check rejects only actual physics bodies.
func _case_proxy_plain_nested_shape() -> void:
	var root := Node3D.new()
	root.name = "NestedShapeProxy"
	var arm := Node3D.new()
	arm.name = "Arm"
	arm.position = Vector3(0.0, 0.25, 0.0)
	var shape := CollisionShape3D.new()
	shape.name = "ArmShape"
	shape.shape = BoxShape3D.new()
	arm.add_child(shape)
	root.add_child(arm)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	var def := _definition(proxy, [])
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var asm := _build(def, node)
	_check("F04_NESTED_SHAPE_PROXY_READY", asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(_codes(asm))])
	_check("F04_NESTED_SHAPE_PROXY_COUNTED", asm.collision_shapes_created == 1
			and _count_colliders(node) == 1,
			"created=%d live=%d" % [asm.collision_shapes_created, _count_colliders(node)])
	asm.teardown()
	_check("F04_NESTED_SHAPE_PROXY_REMOVED", _count_colliders(node) == 0,
			"live after teardown=%d" % _count_colliders(node))
	node.free()


## CollisionPolygon3D is a first-class collider. Counting only CollisionShape3D
## made an airframe whose collision is polygon-only look collider-free, which the
## assembly reports as ASSEMBLY_NO_COLLISION and then tries to "fix".
func _case_polygon_authored_collision() -> void:
	var def := _definition(null, [])
	def.collision_profile = CollisionProfile.new()
	def.collision_profile.collision_id = &"polygon_airframe"
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var polygon := CollisionPolygon3D.new()
	polygon.name = "AuthoredPolygon"
	polygon.polygon = PackedVector2Array([Vector2(-1, -1), Vector2(1, -1), Vector2(1, 1)])
	node.add_child(polygon)
	var asm := _build(def, node)
	_check("F04_POLYGON_AUTHORED_IS_COLLISION", asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(_codes(asm))])
	_check("F04_POLYGON_AUTHORED_NOT_REPORTED_MISSING",
			not _has_diag(asm, "ASSEMBLY_NO_COLLISION"), "codes=%s" % str(_codes(asm)))
	_check("F04_POLYGON_AUTHORED_IS_COUNTED",
			_has_diag(asm, "ASSEMBLY_COLLISION_AUTHORED"), "codes=%s" % str(_codes(asm)))
	asm.teardown()
	_check("F04_POLYGON_AUTHORED_KEPT", is_instance_valid(polygon), "polygon valid")
	node.free()


## And a proxy made of polygons only must be accepted and counted.
func _case_polygon_proxy() -> void:
	var root := Node3D.new()
	root.name = "PolygonProxy"
	var polygon := CollisionPolygon3D.new()
	polygon.name = "ProxyPolygon"
	polygon.polygon = PackedVector2Array([Vector2(-1, -1), Vector2(1, -1), Vector2(1, 1)])
	root.add_child(polygon)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	var def := _definition(proxy, [])
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var asm := _build(def, node)
	_check("F04_POLYGON_PROXY_READY", asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(_codes(asm))])
	_check("F04_POLYGON_PROXY_COUNTED", asm.collision_shapes_created == 1
			and _count_colliders(node) == 1,
			"created=%d live=%d" % [asm.collision_shapes_created, _count_colliders(node)])
	asm.teardown()
	_check("F04_POLYGON_PROXY_REMOVED", _count_colliders(node) == 0,
			"live after teardown=%d" % _count_colliders(node))
	node.free()


# ------------------------------------------------------------------ helpers

## Body-space transform of a named node under the proxy instance. Used instead of
## global_transform so the assertion does not depend on where the body sits.
func _body_space_transform(inst: Node3D, node_name: String) -> Transform3D:
	if inst == null:
		return Transform3D()
	var found := inst.find_child(node_name, true, false) as Node3D
	if found == null:
		return Transform3D()
	return inst.global_transform.affine_inverse() * found.global_transform


func _count_colliders(node: Node) -> int:
	var count := 0
	for child: Node in node.get_children():
		if child is CollisionShape3D or child is CollisionPolygon3D:
			count += 1
		count += _count_colliders(child)
	return count

## L1: the Ka-58 art imports its `BODY-colonly` helper as a StaticBody3D, so a
## proxy carrying one is a realistic file, not a synthetic case. Every
## CollisionObject3D must be rejected, not just RigidBody3D.
func _case_proxy_nested_static_body() -> void:
	_expect_nested_physics("F04_PROXY_NESTED_STATIC_BODY_REJECTED", "StaticBody3D", 0)


func _case_proxy_nested_character_body() -> void:
	_expect_nested_physics("F04_PROXY_NESTED_CHARACTER_BODY_REJECTED", "CharacterBody3D", 0)


func _case_proxy_nested_area() -> void:
	_expect_nested_physics("F04_PROXY_NESTED_AREA_REJECTED", "Area3D", 0)


## Same object, but three Node3D levels down: the walk must be recursive, not a
## scan of the root's direct children.
func _case_proxy_deep_nested_static() -> void:
	_expect_nested_physics("F04_PROXY_DEEP_NESTED_STATIC_REJECTED", "StaticBody3D", 3)


## A rejected proxy must leave the body exactly as it was: no colliders, no
## modules, no profile writes. This is the "no half-assembled vehicle" invariant.
func _case_proxy_failure_leaves_body_untouched() -> void:
	var root := Node3D.new()
	root.name = "BadProtoProxy"
	var physics := StaticBody3D.new()
	physics.name = "ProtoPhysics"
	physics.add_child(_box_shape("ProtoShape"))
	root.add_child(physics)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()

	var def := _definition(proxy, [])
	def.physical_profile = PhysicalProfile.new()
	def.physical_profile.mass = 850.0
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var before_mass := node.mass
	var asm := _build(def, node)
	_check("F04_INVALID_PROXY_NOT_READY", not asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(_codes(asm))])
	_check("F04_INVALID_PROXY_NO_MODULES", asm.module_count() == 0,
			"modules=%d" % asm.module_count())
	_check("F04_INVALID_PROXY_NO_COLLIDERS", _count_shapes(node) == 0,
			"shapes=%d" % _count_shapes(node))
	_check("F04_INVALID_PROXY_MASS_UNCHANGED", is_equal_approx(node.mass, before_mass),
			"before=%.1f after=%.1f" % [before_mass, node.mass])
	asm.teardown()
	_check("F04_INVALID_PROXY_TEARDOWN_SAFE", _count_shapes(node) == 0,
			"shapes after teardown=%d" % _count_shapes(node))
	node.free()


func _expect_nested_physics(name: String, class_name_of_node: String, depth: int) -> void:
	var root := Node3D.new()
	root.name = "NestedPhysicsProxy"
	var parent: Node3D = root
	for i in depth:
		var wrapper := Node3D.new()
		wrapper.name = "Wrapper%d" % i
		parent.add_child(wrapper)
		parent = wrapper
	var physics := _make_physics_object(class_name_of_node)
	physics.name = "Bad%s" % class_name_of_node
	physics.add_child(_box_shape("BadShape"))
	parent.add_child(physics)
	var proxy := AssemblyCloseoutFixture.proxy_scene_of(root)
	root.free()
	_expect_proxy_failure(name, proxy, [], "ASSEMBLY_PROXY_NESTED_PHYSICS_OBJECT")


func _make_physics_object(class_name_of_node: String) -> CollisionObject3D:
	match class_name_of_node:
		"StaticBody3D":
			return StaticBody3D.new()
		"CharacterBody3D":
			return CharacterBody3D.new()
		"Area3D":
			return Area3D.new()
		_:
			return RigidBody3D.new()


func _box_shape(shape_name: String) -> CollisionShape3D:
	var shape := CollisionShape3D.new()
	shape.name = shape_name
	shape.shape = BoxShape3D.new()
	return shape


func _expect_proxy_failure(name: String, proxy: PackedScene, shapes: Array,
		code: String) -> void:
	var def := _definition(proxy, shapes)
	var node := AssemblyCloseoutFixture.body(self, 600.0)
	var asm := _build(def, node)
	_check(name, not asm.is_ready() and _has_diag(asm, code),
			"state=%s codes=%s" % [asm.state_name(), str(_codes(asm))])
	_check(name.replace("_REJECTED", "_ADDS_NOTHING").replace("_REPORTED", "_ADDS_NOTHING"),
			_count_shapes(node) == 0, "shapes under body=%d" % _count_shapes(node))
	asm.teardown()
	node.free()


func _build(def: VehicleDefinition, node: RigidBody3D) -> VehicleAssembly:
	var asm := VehicleAssembly.new()
	asm.configure(def, node, null, null)
	asm.build()
	return asm


func _definition(proxy: PackedScene, shapes: Array) -> VehicleDefinition:
	var control_slot := AssemblyCloseoutFixture.slot("ctl", "control",
			[VehicleCapabilities.CONTROL_YAW], [], [VehicleCapabilities.CH_YAW_TORQUE])
	var def := AssemblyCloseoutFixture.definition([control_slot])
	var collision := CollisionProfile.new()
	collision.collision_id = &"closeout_proxy"
	collision.proxy_scene = proxy
	var typed: Array[Shape3D] = []
	for shape: Shape3D in shapes:
		typed.append(shape)
	collision.shapes = typed
	var transforms: Array[Transform3D] = []
	for i: int in typed.size():
		transforms.append(Transform3D(Basis.IDENTITY, Vector3(float(i) * 0.4, 0.0, 0.0)))
	collision.transforms = transforms
	def.collision_profile = collision
	return def


func _count_shapes(node: Node) -> int:
	var count := 0
	for child: Node in node.get_children():
		if child is CollisionShape3D:
			count += 1
		for grandchild: Node in child.get_children():
			if grandchild is CollisionShape3D:
				count += 1
	return count


func _codes(asm: VehicleAssembly) -> PackedStringArray:
	var out := PackedStringArray()
	for diagnostic: Dictionary in asm.diagnostics:
		out.append(String(diagnostic.get("code", "")))
	return out


func _has_diag(asm: VehicleAssembly, code: String) -> bool:
	for diagnostic: Dictionary in asm.diagnostics:
		if String(diagnostic.get("code", "")) == code:
			return true
	return false


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if condition:
		print("CHECK %s PASS %s" % [name, detail])
	else:
		_fails += 1
		print("CHECK %s FAIL %s" % [name, detail])
