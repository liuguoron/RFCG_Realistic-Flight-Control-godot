extends RefCounted
class_name ForceContribution

## One module's force contribution for one physics frame.
##
## The three values that must never be collapsed into one variable:
##   1. what the control layer asked for      -> ChannelFrame (Phase 2)
##   2. what the actuator actually delivers   -> actuator runtime state
##   3. the resulting force / torque          -> THIS object
##
## application_position is world space metres. `at_center_of_mass` exists
## because several real vehicles shift the application point (the MH-6 tail
## rotor is moved onto the centre of mass in X/Y, keeping only the Z arm -
## see vehicle/mmt_rotor_component.gd:324-334). The contract must be able to
## express both the honest point and an intentional simplification.
##
## Reused every frame; call clear() instead of allocating.

var force_world: Vector3 = Vector3.ZERO
var torque_world: Vector3 = Vector3.ZERO
var application_position: Vector3 = Vector3.ZERO
var at_center_of_mass: bool = false
var source_id: StringName = &""


func set_values(
		new_force_world: Vector3,
		new_torque_world: Vector3,
		new_application_position: Vector3,
		new_source_id: StringName,
		new_at_center_of_mass: bool = false) -> void:
	force_world = new_force_world
	torque_world = new_torque_world
	application_position = new_application_position
	at_center_of_mass = new_at_center_of_mass
	source_id = new_source_id


func copy_from(other: ForceContribution) -> void:
	force_world = other.force_world
	torque_world = other.torque_world
	application_position = other.application_position
	at_center_of_mass = other.at_center_of_mass
	source_id = other.source_id


func clear() -> void:
	force_world = Vector3.ZERO
	torque_world = Vector3.ZERO
	application_position = Vector3.ZERO
	at_center_of_mass = false
	source_id = &""


func is_zero(eps: float = 1e-9) -> bool:
	return force_world.length_squared() < eps * eps \
		and torque_world.length_squared() < eps * eps
