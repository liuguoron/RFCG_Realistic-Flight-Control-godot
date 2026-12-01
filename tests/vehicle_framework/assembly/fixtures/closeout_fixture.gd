extends RefCounted
class_name AssemblyCloseoutFixture

## Shared builders for the Phase 2D closeout tests (FIX-01..04 and the cross-fix
## scenarios). Kept in one place so every test builds the SAME kind of definition
## and the only difference between cases is the thing under test.

const FIXTURE_SCENE := "res://tests/vehicle_framework/assembly/fixtures/fixture_module.tscn"
const FAILING_SCENE := "res://tests/vehicle_framework/assembly/fixtures/fixture_failing_module.tscn"


static func category_of(name: String) -> int:
	match name:
		"control":
			return VehicleModuleSpec.Category.CONTROL
		"thrust":
			return VehicleModuleSpec.Category.THRUST
		"lift":
			return VehicleModuleSpec.Category.LIFT
		"propulsion":
			return VehicleModuleSpec.Category.PROPULSION
		"assist":
			return VehicleModuleSpec.Category.ASSIST
		_:
			return VehicleModuleSpec.Category.UTILITY


static func slot(id: String, category: String, provides: Array, requires: Array,
		channels: Array, enabled: bool = true) -> VehicleModuleInstanceSpec:
	var spec := VehicleModuleSpec.new()
	spec.module_id = StringName(id)
	spec.display_name = "fixture %s" % id
	spec.category = category_of(category)
	spec.module_scene = load(FIXTURE_SCENE) as PackedScene
	var typed_provides: Array[StringName] = []
	for capability: StringName in provides:
		typed_provides.append(capability)
	spec.provides = typed_provides
	var typed_requires: Array[StringName] = []
	for capability: StringName in requires:
		typed_requires.append(capability)
	spec.requires = typed_requires
	var typed_channels: Array[StringName] = []
	for channel: StringName in channels:
		typed_channels.append(channel)
	spec.provides_channels = typed_channels
	var slot := VehicleModuleInstanceSpec.new()
	slot.spec = spec
	slot.enabled = enabled
	return slot


## Control module that always works, plus a thrust module that provides force.
## `auto_force` adds the thrust slot unless the caller already supplied a force
## or propulsion source (otherwise every definition fails DEF_NO_FORCE_SOURCE
## before reaching the case under test).
static func definition(slots: Array, auto_force: bool = true) -> VehicleDefinition:
	var def := VehicleDefinition.new()
	def.vehicle_id = &"closeout_fixture"
	def.display_name = "Closeout fixture"
	def.vehicle_class = &"fixture"
	def.physical_profile = PhysicalProfile.new()
	def.handling_profile = HandlingProfile.new()
	def.control_profile = ControlProfile.new()
	def.camera_profile = CameraProfile.new()
	def.collision_profile = box_collision(Vector3(1.0, 1.0, 1.0))
	var typed: Array[VehicleModuleInstanceSpec] = []
	for entry: VehicleModuleInstanceSpec in slots:
		typed.append(entry)
	if auto_force and not _has_force_source(typed):
		typed.append(slot("drv", "thrust", [VehicleCapabilities.THRUST_FORWARD], [], []))
	def.module_instances = typed
	# The control profile must name a module that actually exists; FIX-02 makes the
	# definition reject a mismatched id, so the fixture has to be honest about it.
	for entry: VehicleModuleInstanceSpec in typed:
		if entry.spec != null and entry.spec.category == VehicleModuleSpec.Category.CONTROL:
			def.control_profile.control_module_id = entry.resolved_id()
			break
	return def


static func box_collision(size: Vector3) -> CollisionProfile:
	var profile := CollisionProfile.new()
	profile.collision_id = &"fixture_box"
	var box := BoxShape3D.new()
	box.size = size
	profile.shapes = [box]
	profile.transforms = [Transform3D.IDENTITY]
	return profile


static func _has_force_source(slots: Array[VehicleModuleInstanceSpec]) -> bool:
	for slot: VehicleModuleInstanceSpec in slots:
		if slot.spec == null:
			continue
		var category := slot.spec.category
		if category == VehicleModuleSpec.Category.THRUST \
				or category == VehicleModuleSpec.Category.LIFT \
				or category == VehicleModuleSpec.Category.PROPULSION:
			return true
	return false


static func body(tree: SceneTree, mass: float = 500.0) -> RigidBody3D:
	var node := RigidBody3D.new()
	node.name = "CloseoutBody"
	node.mass = mass
	tree.root.add_child(node)
	return node


## A proxy scene with `count` CollisionShape3D children under a Node3D root.
## Packed at runtime so the test does not depend on an imported .tscn.
##
## `owner` must be set on every child before `pack()`: PackedScene serialises only
## the nodes it owns, and a runtime `add_child()` leaves `owner` null — packing
## without it yields an EMPTY scene, which then fails as "no collision" and looks
## like a product bug rather than a fixture bug.
static func proxy_scene(count: int, with_shapes: bool = true) -> PackedScene:
	var root := Node3D.new()
	root.name = "ProxyRoot"
	if with_shapes:
		for i: int in count:
			var shape := CollisionShape3D.new()
			shape.name = "ProxyShape%d" % i
			shape.shape = BoxShape3D.new()
			shape.position = Vector3(float(i) * 0.5, 0.0, 0.0)
			root.add_child(shape)
			shape.owner = root
	var packed := PackedScene.new()
	packed.pack(root)
	root.free()
	return packed


static func proxy_scene_of(node: Node) -> PackedScene:
	_own_recursive(node, node)
	var packed := PackedScene.new()
	packed.pack(node)
	return packed


## PackedScene only serialises owned nodes; see proxy_scene() for why.
static func _own_recursive(root: Node, node: Node) -> void:
	for child: Node in node.get_children():
		child.owner = root
		_own_recursive(root, child)
