extends RefCounted
class_name VehicleForceAccumulator

## Per-vehicle, per-frame force sink.
##
## Why it exists: with several lift/thrust modules writing forces straight into
## the rigid body, nobody can say which module produced which torque, and two
## modules can silently fight. Here every module pushes a contribution, the
## owner sums them, and there is exactly ONE place that touches the body.
##
## Hard rule (design doc §4.1): one vehicle has exactly one rigid-body owner.
## apply_to() is the only application entry point in the whole framework, and it
## must be called from that owner's _integrate_forces().
##
## TORQUE OWNERSHIP (Phase 1.1 fix):
## add_force() only RECORDS force + pure torque + world application point. The
## lever arm r x F is computed at READ time, because r depends on the centre of
## mass and the centre of mass can move (fuel, cargo, a payload). Accumulating
## r x F inside add_force() would freeze whatever COM happened to be set when
## the module pushed, and would contradict apply_to(com).
##
##   total_force  = sum(F_i)
##   total_torque = sum(tau_i) + sum((pos_i - com) x F_i)
##
## The force is applied with PhysicsDirectBodyState3D.apply_central_force(), so
## it acts at the centre of mass and contributes NO torque; the (pos - com) x F
## term above is therefore counted exactly once, and a pure force at the COM
## produces no rotation at all. See apply_to() for the API evidence.
##
## No per-frame allocation: the contribution pool grows on demand and is reused.
## The sums are cached until the next add or COM change.

var _pool: Array[ForceContribution] = []
var _used: int = 0
var _center_of_mass: Vector3 = Vector3.ZERO
var _cache_force: Vector3 = Vector3.ZERO
var _cache_torque: Vector3 = Vector3.ZERO
var _cache_valid: bool = false

## Phase 2B-03 ownership audit. `applications_total` counts apply_to() calls
## across the whole run; `last_application_frame` is the physics frame of the
## last one. A test asserts the count grows by exactly one per physics frame and
## that no two applications land on the same frame (double application = P0).
var applications_total: int = 0
var last_application_frame: int = -1


## Starts a new physics frame. Call once, before any module pushes.
## center_of_mass_world is the COM used for lever arms; it may be corrected
## later in the same frame with set_center_of_mass() or apply_to(state, com).
func begin_frame(center_of_mass_world: Vector3 = Vector3.ZERO) -> void:
	_used = 0
	_center_of_mass = center_of_mass_world
	_cache_valid = false


func set_center_of_mass(center_of_mass_world: Vector3) -> void:
	_center_of_mass = center_of_mass_world
	_cache_valid = false


func center_of_mass() -> Vector3:
	return _center_of_mass


func _next_slot() -> ForceContribution:
	if _used >= _pool.size():
		_pool.append(ForceContribution.new())
	var slot: ForceContribution = _pool[_used]
	_used += 1
	return slot


## Records one contribution. Does NOT resolve the lever arm - see the header.
func add_force(
		force_world: Vector3,
		torque_world: Vector3,
		application_position: Vector3,
		source_id: StringName,
		at_center_of_mass: bool = false) -> void:
	var slot := _next_slot()
	slot.set_values(force_world, torque_world, application_position, source_id, at_center_of_mass)
	_cache_valid = false


func add_contribution(contribution: ForceContribution) -> void:
	var slot := _next_slot()
	slot.copy_from(contribution)
	_cache_valid = false


func count() -> int:
	return _used


## Reused-slot capacity. Grows on demand and then stays put; a test asserts it
## stops growing, which is what "no per-frame allocation" means in practice.
func pool_capacity() -> int:
	return _pool.size()


func get_contribution(index: int) -> ForceContribution:
	if index < 0 or index >= _used:
		return null
	return _pool[index]


func _recompute() -> void:
	if _cache_valid:
		return
	var force_sum: Vector3 = Vector3.ZERO
	var torque_sum: Vector3 = Vector3.ZERO
	for i: int in _used:
		var c: ForceContribution = _pool[i]
		force_sum += c.force_world
		torque_sum += c.torque_world
		if not c.at_center_of_mass:
			torque_sum += (c.application_position - _center_of_mass).cross(c.force_world)
	_cache_force = force_sum
	_cache_torque = torque_sum
	_cache_valid = true


func total_force_world() -> Vector3:
	_recompute()
	return _cache_force


func total_torque_world() -> Vector3:
	_recompute()
	return _cache_torque


## Torque about an arbitrary point, without disturbing the cached COM result.
## Used by tests and by HUD readouts that want "torque about this pivot".
func torque_about(point_world: Vector3) -> Vector3:
	var torque_sum: Vector3 = Vector3.ZERO
	for i: int in _used:
		var c: ForceContribution = _pool[i]
		torque_sum += c.torque_world
		if not c.at_center_of_mass:
			torque_sum += (c.application_position - point_world).cross(c.force_world)
	return torque_sum


## The single application point for the whole framework.
##
## WHY apply_central_force() AND NOT apply_force(F):
## PhysicsDirectBodyState3D.apply_force(force, position) takes `position` as an
## OFFSET FROM THE BODY ORIGIN in world space, and Godot then adds r x F
## internally. Passing only the force (Phase 1.1 code) therefore applied the sum
## at the body origin, not at the centre of mass - wrong for any asymmetric
## vehicle, and it also double-counted the torque we had already resolved.
## PhysicsDirectBodyState3D.apply_central_force(force) is documented to act at
## the centre of mass and to produce no torque (verified against the 4.7.2
## ClassDB dump: apply_central_force(force), apply_force(force, position),
## apply_torque(torque), get_center_of_mass()).
##
## So: resultant force -> apply_central_force (no lever arm, COM by definition),
## everything else     -> apply_torque (already contains sum(r x F) exactly once).
## Each contribution's lever arm is resolved here, at apply time, against the COM
## of the frame we are applying in.
##
## COORDINATE SPACE OF THE COM (measured, not assumed):
##   PhysicsDirectBodyState3D.get_center_of_mass() returns the COM as an OFFSET
##   FROM THE BODY ORIGIN, expressed in WORLD AXES - it is a vector, not a
##   position. Probe (Godot 4.7.2): body at (100,10,50) rotated +90 deg about Y,
##   body-local COM offset (0.5,0,0) gives
##       get_center_of_mass()       = (0, 0, -0.5)   <- rotated offset
##       get_center_of_mass_local() = (0.5, 0, 0)    <- local offset
##       transform * com_local      = (100, 10, 49.5) <- real world position
##   Using get_center_of_mass() directly as a world position is therefore only
##   correct while the body sits at the world origin - which is exactly what a
##   naive test does. Always go through com_world_of() below.
static func com_world_of(state: PhysicsDirectBodyState3D) -> Vector3:
	if state == null:
		return Vector3.ZERO
	return state.transform * state.get_center_of_mass_local()


func apply_to(state: PhysicsDirectBodyState3D, center_of_mass_world: Vector3 = Vector3.INF) -> void:
	if state == null:
		return
	if center_of_mass_world != Vector3.INF:
		set_center_of_mass(center_of_mass_world)
	else:
		# Trust the physics server: the COM can have moved this frame.
		var live_com: Vector3 = com_world_of(state)
		if live_com != _center_of_mass:
			set_center_of_mass(live_com)
	var force_sum: Vector3 = total_force_world()
	var torque_sum: Vector3 = total_torque_world()
	if force_sum != Vector3.ZERO:
		state.apply_central_force(force_sum)
	if torque_sum != Vector3.ZERO:
		state.apply_torque(torque_sum)
	applications_total += 1
	last_application_frame = Engine.get_physics_frames()


## Debug helper: "source=force_magnitude" list of the current frame.
func describe() -> String:
	var parts: PackedStringArray = []
	for i: int in _used:
		var c: ForceContribution = _pool[i]
		parts.append("%s:%.1f" % [c.source_id, c.force_world.length()])
	return ", ".join(parts)
