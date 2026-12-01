extends RigidBody3D

## Phase 2B-03 fixture: applies the SAME contributions through the two paths the
## airframe supports, so a test can compare them on identical bodies.
##
##   LEGACY      - each contribution applied on its own, the pre-2B-03 way:
##                 state.apply_force(F, P - origin) + state.apply_torque(tau)
##   ACCUMULATOR - contributions summed by VehicleForceAccumulator and applied
##                 once by the owner: apply_central_force(sum) + apply_torque(sum)
##
## Contributions are declared in BODY space and re-resolved to world space every
## frame, exactly as the airframe's hub point is: a world-fixed point would drift
## away from the moving body and silently grow the lever arm on only one of the
## two paths.
##
## Both paths must produce the same motion, because the accumulator resolves
## sum((P - COM) x F) exactly once and apply_central_force() adds no torque of
## its own. Any double count shows up as a torque difference. Not used by any
## production scene.

enum Mode { LEGACY = 0, ACCUMULATOR = 1 }

var mode: Mode = Mode.ACCUMULATOR
var accumulator: VehicleForceAccumulator = VehicleForceAccumulator.new()

## One entry per contribution:
##   force_local, torque_local, position_local (body space), at_com, source
## `at_com` ignores position_local and uses the live world COM.
var contributions: Array[Dictionary] = []

## Set true by the test once the body is posed; nothing is applied before that.
var enabled: bool = false

## Per-frame observability.
var applied_frames: int = 0
var last_com: Vector3 = Vector3.ZERO
var last_com_local: Vector3 = Vector3.ZERO
var last_force: Vector3 = Vector3.ZERO
var last_torque: Vector3 = Vector3.ZERO

## First applied frame, captured before the body has moved or rotated, so the
## lever arm can be checked against an exact pose-space value.
var first_frame_captured: bool = false
var first_basis: Basis = Basis.IDENTITY
var first_origin: Vector3 = Vector3.ZERO
var first_com: Vector3 = Vector3.ZERO
var first_force: Vector3 = Vector3.ZERO
var first_torque: Vector3 = Vector3.ZERO
var first_count: int = 0
var first_pool_capacity: int = 0


func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	if not enabled:
		return
	var xform: Transform3D = state.transform
	var origin: Vector3 = xform.origin
	var com_world: Vector3 = VehicleForceAccumulator.com_world_of(state)
	last_com = com_world
	last_com_local = state.get_center_of_mass_local()

	# Resolve body-space declarations to world space for THIS frame.
	var world_forces: Array[Vector3] = []
	var world_torques: Array[Vector3] = []
	var world_points: Array[Vector3] = []
	for c: Dictionary in contributions:
		world_forces.append(xform.basis * (c["force_local"] as Vector3))
		world_torques.append(xform.basis * (c["torque_local"] as Vector3))
		world_points.append(com_world if c["at_com"] \
				else xform * (c["position_local"] as Vector3))

	if mode == Mode.ACCUMULATOR:
		accumulator.begin_frame(com_world)
		for i: int in contributions.size():
			accumulator.add_force(world_forces[i], world_torques[i], world_points[i],
					contributions[i]["source"], contributions[i]["at_com"])
		last_force = accumulator.total_force_world()
		last_torque = accumulator.total_torque_world()
		accumulator.apply_to(state, com_world)
	else:
		var force_sum: Vector3 = Vector3.ZERO
		var torque_sum: Vector3 = Vector3.ZERO
		for i: int in contributions.size():
			var f: Vector3 = world_forces[i]
			var tau: Vector3 = world_torques[i]
			force_sum += f
			torque_sum += tau
			if not contributions[i]["at_com"]:
				torque_sum += (world_points[i] - com_world).cross(f)
			if f != Vector3.ZERO:
				state.apply_force(f, world_points[i] - origin)
			if tau != Vector3.ZERO:
				state.apply_torque(tau)
		last_force = force_sum
		last_torque = torque_sum

	if not first_frame_captured:
		first_frame_captured = true
		first_basis = xform.basis
		first_origin = origin
		first_com = com_world
		first_force = last_force
		first_torque = last_torque
		first_count = accumulator.count()
		first_pool_capacity = accumulator.pool_capacity()
	applied_frames += 1


