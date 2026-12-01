extends RefCounted
class_name MH6AssemblyDefinition

## Phase 2D (2D-06): the MH-6 expressed as a VehicleDefinition, so the same
## VehicleAssembly that builds the second configuration also builds this airframe.
##
## What is a MODULE here and what is not (the audit 2D-06 asks for):
##   MODULES (EXTERNAL_NODE, bound by the assembly, capabilities validated):
##     mh6.turboshaft     propulsion   provides power.shaft, energy.fuel
##     mh6.main_rotor     lift         requires power.shaft + the cyclic channels
##     mh6.tail_rotor     thrust       requires power.shaft + tail channel
##     mh6.input_filter   control      provides the four MH-6 command channels
##   NOT A MODULE, deliberately:
##     MMTHeliBody        the single body owner - a module must never own the body
##     transmission       a drivetrain part with no capability of its own; the
##                        assembly records it as a SUPPORT NODE (real, bound,
##                        not pretending to be compositional)
##     MMTHeliPlayerController / MMTHeliInputState
##                        input plumbing, not a module: it produces a
##                        VehicleCommand, which is the framework-level object
##     FCS / allocator / actuator frame
##                        the control LAW (2C). Wrapping it as modules would
##                        claim it is swappable, which 2C explicitly did not do
##     visual rotor meshes, camera
##                        visual layer, bound through the rig map / camera profile
##
## The specs deliberately carry no `module_scene`: each slot names the node that
## already exists in the airframe. That is the transitional binding 2D-06 permits,
## and the report states it plainly instead of pretending the nodes were created.
##
## The physical profile is all zeros, which by contract means "do not override
## the rigid body" - the MH-6 sets its mass, CoM and damping in its own _ready(),
## and re-applying different values here would be a silent flight-model change.

const MODULE_TURBOSHAFT := &"mh6.turboshaft"
const MODULE_MAIN_ROTOR := &"mh6.main_rotor"
const MODULE_TAIL_ROTOR := &"mh6.tail_rotor"
const MODULE_INPUT_FILTER := &"mh6.input_filter"

const SUPPORT_TRANSMISSION := &"mh6.transmission"

## Body-relative authored node paths. These are the MOUNT points for the
## transition; they are not force application points (2B-01 keeps those inside
## the rotor component).
const ANCHOR_TURBOSHAFT := &"MMT_Physics_Nodes/Drivetrain/Turboshaft"
const ANCHOR_MAIN_ROTOR := &"MMT_Physics_Nodes/Rotors/MainRotor"
const ANCHOR_TAIL_ROTOR := &"MMT_Physics_Nodes/Rotors/TailRotor"
const ANCHOR_INPUT_FILTER := &"MMT_Physics_Nodes/Drivetrain/InputFilter"


static func definition() -> VehicleDefinition:
	var def := VehicleDefinition.new()
	def.vehicle_id = &"mh6_little_bird"
	def.display_name = "MH-6 Little Bird (2D assembly view)"
	def.vehicle_class = &"rotorcraft"
	def.simulation_tier = VehicleDefinition.Tier.ASSISTED

	var physical := PhysicalProfile.new()
	# 0 = keep the body's own value (see the class comment).
	physical.mass = 0.0
	physical.center_of_mass_offset = Vector3.ZERO
	physical.gravity_scale = 1.0

	var handling := HandlingProfile.new()
	var control := ControlProfile.new()
	control.control_module_id = MODULE_INPUT_FILTER
	control.initial_mode = &"mh6.assisted"
	var camera := CameraProfile.new()

	var collisions := CollisionProfile.new()
	collisions.collision_id = &"mh6_authored"
	# Shapes are authored in the scene (18 CollisionShape3D). The assembly records
	# that it did not create them instead of pretending the profile built them.

	def.physical_profile = physical
	def.handling_profile = handling
	def.control_profile = control
	def.camera_profile = camera
	def.collision_profile = collisions

	var rig := VisualRigMap.new()
	rig.bindings[VisualSemantics.ROTOR_MAIN_SPIN] = NodePath("MMT_Visual_Nodes/MainRotorVisual")
	rig.bindings[VisualSemantics.ROTOR_TAIL_SPIN] = NodePath("MMT_Visual_Nodes/TailRotorVisual")
	rig.bindings[VisualSemantics.ANCHOR_CAMERA_TARGET] = NodePath("MMT_Visual_Nodes")
	rig.required_bindings = [VisualSemantics.ROTOR_MAIN_SPIN, VisualSemantics.ROTOR_TAIL_SPIN]
	rig.optional_bindings = [VisualSemantics.ANCHOR_CAMERA_TARGET]
	def.visual_rig_map = rig

	def.module_instances = [
		_slot(_turboshaft_spec(), ANCHOR_TURBOSHAFT, 0),
		_input_filter_spec_slot(),
		_slot(_main_rotor_spec(), ANCHOR_MAIN_ROTOR, 10),
		_slot(_tail_rotor_spec(), ANCHOR_TAIL_ROTOR, 20),
	]
	return def


static func _slot(spec: VehicleModuleSpec, anchor: StringName, order: int) -> VehicleModuleInstanceSpec:
	var slot := VehicleModuleInstanceSpec.new()
	slot.spec = spec
	slot.attachment_target = anchor
	slot.init_order = order
	return slot


static func _input_filter_spec_slot() -> VehicleModuleInstanceSpec:
	var slot := VehicleModuleInstanceSpec.new()
	slot.spec = _input_filter_spec()
	slot.attachment_target = ANCHOR_INPUT_FILTER
	slot.init_order = 5
	return slot


static func _base_spec(id: StringName, title: String, category: int) -> VehicleModuleSpec:
	var spec := VehicleModuleSpec.new()
	spec.module_id = id
	spec.display_name = title
	spec.category = category
	spec.assembly_mode = VehicleModuleSpec.AssemblyMode.EXTERNAL_NODE
	return spec


static func _turboshaft_spec() -> VehicleModuleSpec:
	var spec := _base_spec(MODULE_TURBOSHAFT, "MH-6 turboshaft", VehicleModuleSpec.Category.PROPULSION)
	spec.provides = [VehicleCapabilities.POWER_SHAFT, VehicleCapabilities.ENERGY_FUEL]
	spec.requires = []
	return spec


static func _main_rotor_spec() -> VehicleModuleSpec:
	var spec := _base_spec(MODULE_MAIN_ROTOR, "MH-6 main rotor", VehicleModuleSpec.Category.LIFT)
	spec.provides = [VehicleCapabilities.LIFT_COLLECTIVE_ROTOR]
	spec.requires = [VehicleCapabilities.POWER_SHAFT,
			VehicleCapabilities.CONTROL_COLLECTIVE,
			VehicleCapabilities.CONTROL_PITCH,
			VehicleCapabilities.CONTROL_ROLL]
	spec.requires_channels = [VehicleCapabilities.CH_COLLECTIVE,
			VehicleCapabilities.CH_CYCLIC_PITCH,
			VehicleCapabilities.CH_CYCLIC_ROLL]
	return spec


static func _tail_rotor_spec() -> VehicleModuleSpec:
	var spec := _base_spec(MODULE_TAIL_ROTOR, "MH-6 tail rotor", VehicleModuleSpec.Category.THRUST)
	spec.provides = [VehicleCapabilities.THRUST_DIRECTIONAL]
	spec.requires = [VehicleCapabilities.POWER_SHAFT, VehicleCapabilities.CONTROL_YAW]
	spec.requires_channels = [VehicleCapabilities.CH_TAIL_COLLECTIVE]
	return spec


static func _input_filter_spec() -> VehicleModuleSpec:
	var spec := _base_spec(MODULE_INPUT_FILTER, "MH-6 input filter / FCS", VehicleModuleSpec.Category.CONTROL)
	spec.provides = [VehicleCapabilities.CONTROL_PITCH, VehicleCapabilities.CONTROL_ROLL,
			VehicleCapabilities.CONTROL_YAW, VehicleCapabilities.CONTROL_COLLECTIVE]
	spec.provides_channels = [VehicleCapabilities.CH_COLLECTIVE,
			VehicleCapabilities.CH_CYCLIC_PITCH,
			VehicleCapabilities.CH_CYCLIC_ROLL,
			VehicleCapabilities.CH_TAIL_COLLECTIVE]
	# The FCS reads the shared motion snapshot, never a node path (2C-01).
	spec.requires = [&"motion_state.orientation", &"motion_state.velocity",
			&"motion_state.altitude", &"measure.ground_contact"]
	return spec
