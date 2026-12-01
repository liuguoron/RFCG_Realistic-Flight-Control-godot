extends RefCounted
class_name VehicleModuleCatalog

## Static catalogue of module SPECS plus three reference definitions
## (helicopter, quadrotor, fixed wing).
##
## What this is: the module descriptions the compatibility validator checks.
## What this is NOT: module implementations. No module in this catalogue moves a
## rigid body yet - Phase 1.1 only proves that the vocabulary and the definition
## structure can express these three vehicles at all. The `module_scene` of every
## entry is a placeholder Node3D so that the "must not be a RigidBody3D" rule can
## actually be evaluated; Phase 2 replaces the placeholder with a real scene.
##
## Why a code catalogue and not .tres files: a .tres per module would be ten files
## that differ by five lines, and every rename would have to be repeated in all
## of them. Serialising the catalogue becomes worthwhile when modules carry real
## parameter resources (Phase 2), not before.

const C := VehicleModuleSpec.Category

const TIER_ALL := [
	VehicleDefinition.Tier.ARCADE,
	VehicleDefinition.Tier.ASSISTED,
	VehicleDefinition.Tier.DETAILED_LITE,
]

static var _placeholder_scenes: Dictionary = {}
static var _visual_scene_cache: PackedScene = null
static var _specs_cache: Dictionary = {}


# ------------------------------------------------------------------ spec making

static func get_spec(module_id: StringName) -> VehicleModuleSpec:
	if _specs_cache.has(module_id):
		return _specs_cache[module_id]
	_build_catalogue()
	return _specs_cache.get(module_id)


static func all_specs() -> Array[VehicleModuleSpec]:
	_build_catalogue()
	var out: Array[VehicleModuleSpec] = []
	for id: StringName in _specs_cache.keys():
		out.append(_specs_cache[id])
	return out


## Shared, reusable spec so that two definitions referencing "rotorcraft" really
## reference the same resource - which is the static/dynamic separation the
## framework promises.
static func _spec(module_id: String, display_name: String, category: int,
		provides: Array, requires: Array = [],
		writes: Array = [], reads: Array = [],
		modifies: Array = [], assist_priority: int = 0,
		tiers: Array = TIER_ALL, requires_any: Array = []) -> VehicleModuleSpec:
	var spec := VehicleModuleSpec.new()
	spec.module_id = StringName(module_id)
	spec.display_name = display_name
	spec.category = category
	for cap: StringName in provides:
		spec.provides.append(cap)
	for cap: StringName in requires:
		spec.requires.append(cap)
	for cap: StringName in requires_any:
		spec.requires_any.append(cap)
	for ch: StringName in writes:
		spec.provides_channels.append(ch)
	for ch: StringName in reads:
		spec.requires_channels.append(ch)
	for ch: StringName in modifies:
		spec.modifies_channels.append(ch)
	for tier: int in tiers:
		spec.supported_tiers.append(tier)
	spec.assist_priority = assist_priority
	spec.module_scene = _placeholder_scene(module_id)
	return spec


static func _build_catalogue() -> void:
	if not _specs_cache.is_empty():
		return
	var C_ := VehicleCapabilities

	# --- propulsion ---------------------------------------------------------
	_put(_spec("turboshaft", "Turboshaft engine",
			C.PROPULSION, [C_.POWER_SHAFT, C_.ENERGY_FUEL]))
	_put(_spec("electric_motor", "Electric motor",
			C.PROPULSION, [C_.POWER_ELECTRIC, C_.ENERGY_ELECTRIC]))
	_put(_spec("jet_engine", "Jet engine",
			C.PROPULSION, [C_.THRUST_FORWARD, C_.PROPULSION_THRUST, C_.ENERGY_FUEL],
			[], [], [C_.CH_THROTTLE]))

	# --- lift / thrust ------------------------------------------------------
	_put(_spec("main_rotor_lift", "Collective-pitch main rotor",
			C.LIFT, [C_.LIFT_COLLECTIVE_ROTOR, C_.LIFT_VERTICAL],
			[C_.POWER_SHAFT], [],
			[C_.CH_COLLECTIVE, C_.CH_CYCLIC_PITCH, C_.CH_CYCLIC_ROLL]))
	_put(_spec("tail_rotor_thrust", "Anti-torque tail rotor",
			C.THRUST, [C_.THRUST_DIRECTIONAL],
			[C_.POWER_SHAFT], [], [C_.CH_TAIL_COLLECTIVE]))
	_put(_spec("multirotor_thrust", "Multirotor motor group",
			C.LIFT, [C_.LIFT_VERTICAL],
			[C_.POWER_ELECTRIC], [],
			[C_.CH_MOTOR_MIX_0, C_.CH_MOTOR_MIX_1, C_.CH_MOTOR_MIX_2, C_.CH_MOTOR_MIX_3]))
	_put(_spec("wing_lift", "Wing lift",
			C.LIFT, [C_.LIFT_WING],
			[C_.THRUST_FORWARD, &"measure.airspeed"]))
	_put(_spec("control_surface_thrust", "Aileron / elevator / rudder forces",
			C.THRUST, [C_.THRUST_DIRECTIONAL],
			[&"measure.airspeed"], [],
			[C_.CH_ELEVATOR, C_.CH_AILERON_LEFT, C_.CH_AILERON_RIGHT, C_.CH_RUDDER]))
	_put(_spec("anti_gravity_lift", "Anti-gravity lift pad",
			C.LIFT, [C_.LIFT_ANTI_GRAVITY, C_.LIFT_VERTICAL],
			[], [], [C_.CH_LIFT_BIAS]))

	# --- control ------------------------------------------------------------
	_put(_spec("rotorcraft", "Rotorcraft control (helicopter)",
			C.CONTROL, [C_.CONTROL_PITCH, C_.CONTROL_ROLL, C_.CONTROL_YAW, C_.CONTROL_COLLECTIVE],
			[C_.LIFT_COLLECTIVE_ROTOR, &"motion_state.orientation"],
			[C_.CH_COLLECTIVE, C_.CH_CYCLIC_PITCH, C_.CH_CYCLIC_ROLL, C_.CH_TAIL_COLLECTIVE]))
	_put(_spec("multirotor_arcade", "Multirotor control (arcade)",
			C.CONTROL, [C_.CONTROL_PITCH, C_.CONTROL_ROLL, C_.CONTROL_YAW, C_.CONTROL_THROTTLE],
			[C_.LIFT_VERTICAL, &"motion_state.orientation"],
			[C_.CH_MOTOR_MIX_0, C_.CH_MOTOR_MIX_1, C_.CH_MOTOR_MIX_2, C_.CH_MOTOR_MIX_3],
			[], [], 0, [VehicleDefinition.Tier.ARCADE, VehicleDefinition.Tier.ASSISTED]))
	_put(_spec("fixed_wing", "Fixed wing control",
			C.CONTROL, [C_.CONTROL_PITCH, C_.CONTROL_ROLL, C_.CONTROL_YAW,
			C_.CONTROL_THROTTLE, C_.CONTROL_SURFACES],
			[C_.LIFT_WING, &"motion_state.orientation"],
			[C_.CH_ELEVATOR, C_.CH_AILERON_LEFT, C_.CH_AILERON_RIGHT,
			C_.CH_RUDDER, C_.CH_THROTTLE],
			[], [], 0, [VehicleDefinition.Tier.ASSISTED, VehicleDefinition.Tier.DETAILED_LITE]))
	_put(_spec("scifi_hover", "Sci-fi hover control",
			C.CONTROL, [C_.CONTROL_PITCH, C_.CONTROL_ROLL, C_.CONTROL_YAW, C_.CONTROL_COLLECTIVE],
			[C_.LIFT_ANTI_GRAVITY],
			[C_.CH_LIFT_BIAS, C_.CH_TILT_X, C_.CH_TILT_Z, C_.CH_YAW_TORQUE],
			[], [], 0, [VehicleDefinition.Tier.ARCADE]))

	# --- assist -------------------------------------------------------------
	_put(_spec("stability_aug", "Stability augmentation",
			C.ASSIST, [C_.ASSIST_STABILITY], [&"motion_state.orientation"],
			[], [], [C_.BIAS_PITCH, C_.BIAS_ROLL, C_.BIAS_YAW], 10))
	_put(_spec("alt_hold", "Altitude hold",
			C.ASSIST, [C_.ASSIST_ALT_HOLD], [&"motion_state.altitude"],
			[], [], [C_.CH_COLLECTIVE], 20))
	_put(_spec("heading_hold", "Heading hold",
			C.ASSIST, [C_.ASSIST_HEADING_HOLD], [&"motion_state.orientation"],
			[], [], [C_.BIAS_YAW], 20))
	_put(_spec("hover_assist", "Hover assist",
			C.ASSIST, [C_.ASSIST_HOVER], [&"motion_state.altitude", &"motion_state.velocity"],
			[], [], [], 30))


static func _put(spec: VehicleModuleSpec) -> void:
	_specs_cache[spec.module_id] = spec


# --------------------------------------------------------------- placeholders

static func _placeholder_scene(module_id: String) -> PackedScene:
	if _placeholder_scenes.has(module_id):
		return _placeholder_scenes[module_id]
	var node := Node3D.new()
	node.name = "Module_%s" % module_id
	var packed := _pack(node)
	node.free()
	_placeholder_scenes[module_id] = packed
	return packed


static func visual_scene() -> PackedScene:
	if _visual_scene_cache != null:
		return _visual_scene_cache
	var root := Node3D.new()
	root.name = "VehicleVisualRoot"
	var body := Node3D.new()
	body.name = "Body"
	root.add_child(body)
	var rotor := Node3D.new()
	rotor.name = "MainRotor"
	root.add_child(rotor)
	var armature := Skeleton3D.new()
	armature.name = "Armature"
	root.add_child(armature)
	armature.add_bone("RotorBone")
	body.owner = root
	rotor.owner = root
	armature.owner = root
	var packed := _pack(root)
	root.free()
	_visual_scene_cache = packed
	return packed


static func _pack(node: Node) -> PackedScene:
	var scene := PackedScene.new()
	var err := scene.pack(node)
	if err != OK:
		push_error("VehicleModuleCatalog: failed to pack placeholder scene (%d)" % err)
	return scene


# --------------------------------------------------------------- definitions

static func _base_definition(id: String, name: String, tier: int) -> VehicleDefinition:
	var def := VehicleDefinition.new()
	def.vehicle_id = StringName(id)
	def.display_name = name
	def.simulation_tier = tier
	def.visual_scene = visual_scene()
	def.physical_profile = PhysicalProfile.new()
	def.handling_profile = HandlingProfile.new()
	def.control_profile = ControlProfile.new()
	def.camera_profile = CameraProfile.new()
	def.collision_profile = _collision_box()
	return def


## Placeholder collision: one box, deliberately independent of the visual scene.
## A real vehicle replaces this with its own CollisionProfile.
static func _collision_box() -> CollisionProfile:
	var coll := CollisionProfile.new()
	coll.collision_id = &"reference_box"
	var box := BoxShape3D.new()
	box.size = Vector3(2.0, 1.6, 5.0)
	coll.shapes = [box]
	coll.transforms = [Transform3D(Basis.IDENTITY, Vector3(0.0, 0.2, 0.0))]
	return coll


## Paths are relative to the visual root (see VisualRigMap). A semantic may be
## declared either as a node binding or as a bone binding, never both.
static func _rig_map(bindings: Dictionary, required: Array,
		bones: Dictionary = {}) -> VisualRigMap:
	var rig := VisualRigMap.new()
	rig.bindings = bindings
	var required_typed: Array[StringName] = []
	for item: StringName in required:
		required_typed.append(item)
	rig.required_bindings = required_typed
	rig.bone_bindings = bones
	return rig


static func mh6_definition() -> VehicleDefinition:
	var def := _base_definition("mh6_little_bird", "MH-6 Little Bird",
			VehicleDefinition.Tier.DETAILED_LITE)
	def.propulsion_modules = [get_spec(&"turboshaft")]
	def.force_modules = [get_spec(&"main_rotor_lift"), get_spec(&"tail_rotor_thrust")]
	def.control_modules = [get_spec(&"rotorcraft")]
	def.assist_modules = [get_spec(&"stability_aug"), get_spec(&"alt_hold")]
	def.control_profile.control_module_id = &"rotorcraft"
	def.control_profile.assist_module_ids = [&"stability_aug", &"alt_hold"]
	def.visual_rig_map = _rig_map(
			{&"anchor.camera_target": NodePath("Body")},
			[&"rotor.main.spin", &"anchor.camera_target"],
			{&"rotor.main.spin": {"skeleton": NodePath("Armature"), "bone": &"RotorBone"}})
	def.notes = "Reference definition for the existing MH-6. Static description only: the live aircraft still runs on the original MH-6 chain."
	return def


static func quadrotor_definition() -> VehicleDefinition:
	var def := _base_definition("test_quad", "Reference Quadrotor",
			VehicleDefinition.Tier.ARCADE)
	def.propulsion_modules = [get_spec(&"electric_motor")]
	def.force_modules = [get_spec(&"multirotor_thrust")]
	def.control_modules = [get_spec(&"multirotor_arcade")]
	def.assist_modules = [get_spec(&"stability_aug")]
	def.control_profile.control_module_id = &"multirotor_arcade"
	def.control_profile.assist_module_ids = [&"stability_aug"]
	def.visual_rig_map = _rig_map({&"anchor.camera_target": NodePath("Body")}, [])
	def.notes = "Static composition proof: four motors, one thrust group, arcade control."
	return def


static func fixed_wing_definition() -> VehicleDefinition:
	var def := _base_definition("test_fixed_wing", "Reference Fixed Wing",
			VehicleDefinition.Tier.ASSISTED)
	def.propulsion_modules = [get_spec(&"jet_engine")]
	def.force_modules = [get_spec(&"wing_lift"), get_spec(&"control_surface_thrust")]
	def.control_modules = [get_spec(&"fixed_wing")]
	def.assist_modules = [get_spec(&"stability_aug")]
	def.control_profile.control_module_id = &"fixed_wing"
	def.control_profile.assist_module_ids = [&"stability_aug"]
	def.visual_rig_map = _rig_map(
			{&"surfaces.elevator": NodePath("Body"),
			&"anchor.camera_target": NodePath("Body")},
			[&"surfaces.elevator"])
	def.notes = "Static composition proof: jet thrust, wing lift, control surfaces as a force module."
	return def


static func reference_definitions() -> Array[VehicleDefinition]:
	return [mh6_definition(), quadrotor_definition(), fixed_wing_definition()]
