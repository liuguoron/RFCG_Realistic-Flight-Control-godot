extends RefCounted
class_name MH6ControlExtension

## Phase 2C-01 — MH-6 specific control feedback, sampled ONCE per frame by the
## body owner and then handed to the FCS as read-only data.
##
## Why this exists: the Phase 2C rule is that no control module may touch the
## rigid body or walk the scene tree. The MH-6 FCS needs a handful of values that
## are genuinely airframe-specific (tail arm, rotor max lift, RPM feedback, the
## radar's physics space). Those live here instead of on `RigidBody3D`, so
## `MMTCFSFrame` can stay a pure snapshot and a second vehicle can supply its own
## extension without touching the FCS.
##
## Everything is captured with the SAME body transform inside one frame, so the
## tail arm and the COM can never come from two different moments.

## --- Airframe ---------------------------------------------------------------
var mass: float = 0.0
## Tail rotor hub distance from the COM along the body +Z axis, metres, floored
## at 0.1 exactly as the pre-2C code did (`maxf(absf(...), 0.1)`).
var tail_arm_z: float = 0.1
var has_tail_rotor: bool = false

## --- Rotor feedback ---------------------------------------------------------
var main_rpm: float = 0.0
var tail_rpm: float = 0.0
var engine_rpm: float = 0.0
## `(tail_rpm / reference_hover_rpm)^2`, floored at 0.1 (legacy expression).
var tail_rpm_ratio_squared: float = 0.1
var tail_max_lift_force: float = 0.0

## --- Sensors ----------------------------------------------------------------
## Physics space + body RID for the radar raycast. The FCS may query the space
## through these two values; it never resolves them from a node.
var space_state: PhysicsDirectSpaceState3D = null
var body_rid: RID = RID()

## --- HUD mirror -------------------------------------------------------------
## Rotor debug values the HUD reads. Captured here so the filter does not have to
## call `get()` on a node path.
var hud_cyclic_pitch: float = 0.0
var hud_cyclic_roll: float = 0.0
var hud_tilt_x: float = 0.0
var hud_tilt_z: float = 0.0
var hud_collective: float = 0.0

## --- Validity ---------------------------------------------------------------
## True when a body with the expected MH-6 nodes was captured this frame.
var valid: bool = false
var tick: int = -1

## The rigid body's basis, captured verbatim.
##
## VehicleMotionState carries `orientation` as a Quaternion (the framework's
## canonical form). Converting that quaternion back to a Basis is *almost* the
## same matrix but not bit-identical (float round-trip, ~1e-7 per element), and
## the MH-6 control law is sensitive enough that the Golden replay notices. The
## exact basis therefore travels in the extension, which is where airframe-specific
## sampling is allowed to live.
var body_basis: Basis = Basis.IDENTITY


## Captures every airframe-specific value from the MH-6 scene in one pass.
## This is the ONLY place in the control chain that reads rotor nodes/body fields.
func capture(heli: RigidBody3D, main_rotor: MMTRotorComponent,
		tail_rotor: MMTRotorComponent) -> void:
	valid = false
	tick = Engine.get_physics_frames()
	if heli == null:
		return

	mass = heli.mass
	space_state = heli.get_world_3d().direct_space_state if heli.is_inside_tree() else null
	body_rid = heli.get_rid()
	body_basis = heli.global_transform.basis

	if tail_rotor != null:
		has_tail_rotor = true
		tail_arm_z = maxf(absf(heli.to_local(tail_rotor.global_position).z
				- heli.center_of_mass.z), 0.1)
		tail_rpm = tail_rotor.rotor_rpm
		tail_max_lift_force = tail_rotor.max_lift_force
		tail_rpm_ratio_squared = maxf(
				pow(tail_rotor.rotor_rpm / maxf(tail_rotor.reference_hover_rpm, 1.0), 2.0), 0.1)
	else:
		has_tail_rotor = false
		tail_arm_z = 0.1
		tail_rpm = 0.0
		tail_max_lift_force = 0.0
		tail_rpm_ratio_squared = 0.1

	if main_rotor != null:
		main_rpm = main_rotor.rotor_rpm
		hud_collective = main_rotor.current_collective
		var info: Dictionary = main_rotor.get_debug_info()
		hud_cyclic_pitch = float(info.get("cyclic_pitch", 0.0))
		hud_cyclic_roll = float(info.get("cyclic_roll", 0.0))
		hud_tilt_x = float(info.get("tilt_x", 0.0))
		hud_tilt_z = float(info.get("tilt_z", 0.0))
	else:
		main_rpm = 0.0

	valid = true


## Captures the engine RPM, which lives on a third node the FCS never needs to
## find. Split out because the body already has the turboshaft reference.
func capture_engine(rpm: float) -> void:
	engine_rpm = rpm
