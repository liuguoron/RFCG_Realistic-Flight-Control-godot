extends RigidBody3D

## Test fixture: proves that VehicleForceAccumulator.apply_to() is a working
## single application point, driven from a real _integrate_forces pass.
## Not used by any production scene.
##
## Phase 1.1.1: the fixture can now push the force at a chosen world point
## (application_offset from the body origin) or at the centre of mass, and it
## records the COM / inverse inertia the physics server actually reported, so
## the test never has to guess either one.

var accumulator: VehicleForceAccumulator = null
var force_world: Vector3 = Vector3.ZERO
var torque_world: Vector3 = Vector3.ZERO
## World-space offset from the body origin where force_world is applied.
var application_offset: Vector3 = Vector3.ZERO
## When true the force is pushed at the centre of mass (no lever arm).
var force_at_com: bool = false

var applied_frames: int = 0
## World position of the centre of mass (transform * com_local).
var last_com: Vector3 = Vector3.ZERO
## What get_center_of_mass() reports: an OFFSET from the body origin in world
## axes, NOT a position. Recorded so a test can prove the code no longer
## mistakes one for the other.
var last_com_offset: Vector3 = Vector3.ZERO
## Sum(r x F) the accumulator resolved this frame, world space.
var last_torque: Vector3 = Vector3.ZERO
var last_inverse_inertia: Vector3 = Vector3.ZERO

## Set to true by a test right before it wants the next frame captured. The
## frame captures the values BEFORE the body has had time to rotate, so the
## lever arm can be checked against an exact analytic value.
var capture_first: bool = false
var first_com: Vector3 = Vector3.ZERO
var first_com_offset: Vector3 = Vector3.ZERO
var first_torque: Vector3 = Vector3.ZERO


func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	if accumulator == null:
		return
	var com_world: Vector3 = VehicleForceAccumulator.com_world_of(state)
	var point: Vector3 = com_world if force_at_com else global_position + application_offset
	accumulator.begin_frame(com_world)
	accumulator.add_force(force_world, torque_world, point, &"probe", force_at_com)
	# No explicit COM: exercise the default resolution path (the one under test).
	accumulator.apply_to(state)
	applied_frames += 1
	last_com = com_world
	last_com_offset = state.get_center_of_mass()
	last_torque = accumulator.total_torque_world()
	last_inverse_inertia = state.get_inverse_inertia()
	if capture_first:
		capture_first = false
		first_com = com_world
		first_com_offset = last_com_offset
		first_torque = last_torque
