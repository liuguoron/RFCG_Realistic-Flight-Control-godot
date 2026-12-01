extends RefCounted
class_name MH6ForceShadowTypes

## Phase 2B-02 — vocabulary for the MH-6 shadow force capture.
##
## Pure data definitions. No node access, no physics, no side effects.
##
## The four sources captured here are exactly the ones whose numbers are
## produced inside MMTRotorComponent / MMTHeliBody:
##
##   F1 MAIN_ROTOR_THRUST    lift_force_world at the main hub
##   F2 MAIN_ROTOR_REACTION  pure yaw torque about the body +Y axis
##   F3 TAIL_ROTOR_THRUST    lift_force_world at the VIRTUAL tail hub
##   F4 FUSELAGE_DRAG        central force at the centre of mass
##
## Everything else (F5 damping, F6 gyroscopic torque, gravity, contacts,
## engine/transmission torque) is deliberately NOT represented here; see
## docs/vehicle_framework/MH6_FORCE_SOURCE_AUDIT_V2.md for the classification.

enum Source {
	MAIN_ROTOR_THRUST = 0,
	MAIN_ROTOR_REACTION = 1,
	TAIL_ROTOR_THRUST = 2,
	FUSELAGE_DRAG = 3,
}

enum Stage {
	## Inside MMTRotorComponent.apply_custom_forces(), while integrating rotors.
	ROTOR_STEP = 0,
	## Inside MMTHeliBody._integrate_forces(), after the rotor step.
	BODY_AERO_STEP = 1,
}

enum Status {
	VALID = 0,
	## The source exists but produced no contribution this frame (below its
	## own threshold). Honest "nothing was applied", not an error.
	SKIPPED = 1,
	## The recorder refused the record (duplicate source, invalid payload).
	REJECTED = 2,
}

const SOURCE_COUNT: int = 4


static func source_name(source: int) -> StringName:
	match source:
		Source.MAIN_ROTOR_THRUST:
			return &"F1_MAIN_ROTOR_THRUST"
		Source.MAIN_ROTOR_REACTION:
			return &"F2_MAIN_ROTOR_REACTION"
		Source.TAIL_ROTOR_THRUST:
			return &"F3_TAIL_ROTOR_THRUST"
		Source.FUSELAGE_DRAG:
			return &"F4_FUSELAGE_DRAG"
	return &"UNKNOWN"


static func stage_name(stage: int) -> StringName:
	match stage:
		Stage.ROTOR_STEP:
			return &"ROTOR_STEP"
		Stage.BODY_AERO_STEP:
			return &"BODY_AERO_STEP"
	return &"UNKNOWN_STAGE"


static func status_name(status: int) -> String:
	match status:
		Status.VALID:
			return "VALID"
		Status.SKIPPED:
			return "SKIPPED"
		Status.REJECTED:
			return "REJECTED"
	return "UNKNOWN_STATUS"


## True when the source is one that must appear every frame (main rotor and
## fuselage drag always exist; the tail rotor always exists on MH-6 too).
static func is_expected(source: int) -> bool:
	return source >= 0 and source < SOURCE_COUNT


## One captured contribution. Reused across frames to avoid per-frame churn.
##
## Three coordinate notions that must never be conflated:
##   application_position_world  absolute world point (metres)
##   lever_arm_world            application_position_world - COM (metres)
##   (the engine's own offset)  application_position_world - body origin
## Only the first is stored; the other two are derived on demand.
class Record extends RefCounted:
	var source: int = -1
	var stage: int = Stage.ROTOR_STEP
	var status: int = Status.VALID
	var force_world: Vector3 = Vector3.ZERO
	var torque_world: Vector3 = Vector3.ZERO
	var application_position_world: Vector3 = Vector3.ZERO
	var at_center_of_mass: bool = false
	var note: StringName = &""
	## Source-specific diagnostics, documented in MH6_FORCE_SHADOW_DATA_SCHEMA.
	var aux: Dictionary = {}

	func reset() -> void:
		source = -1
		stage = Stage.ROTOR_STEP
		status = Status.VALID
		force_world = Vector3.ZERO
		torque_world = Vector3.ZERO
		application_position_world = Vector3.ZERO
		at_center_of_mass = false
		note = &""
		aux.clear()

	## Reads a numeric aux entry, returning `fallback` when the source did not
	## record it (each source only fills its own keys). Never casts blindly.
	func aux_float(key: String, fallback: float = 0.0) -> float:
		if not aux.has(key):
			return fallback
		var value: Variant = aux[key]
		if value is float or value is int:
			return float(value)
		return fallback

	func is_valid() -> bool:
		return status == Status.VALID

	func lever_arm(center_of_mass_world: Vector3) -> Vector3:
		return application_position_world - center_of_mass_world

	## The torque this contribution adds purely because its force is applied off
	## the centre of mass. Zero for COM-aligned contributions, by contract.
	func torque_from_force(center_of_mass_world: Vector3) -> Vector3:
		if at_center_of_mass:
			return Vector3.ZERO
		return lever_arm(center_of_mass_world).cross(force_world)

	func source_name() -> StringName:
		return MH6ForceShadowTypes.source_name(source)

	func stage_name() -> StringName:
		return MH6ForceShadowTypes.stage_name(stage)

	func status_name() -> String:
		return MH6ForceShadowTypes.status_name(status)
