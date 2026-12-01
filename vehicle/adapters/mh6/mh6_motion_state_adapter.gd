extends RefCounted
class_name MH6MotionStateAdapter

## Phase 2A - MH-6 -> VehicleMotionState (read-only).
##
## Wraps an existing MMTHeliBody and copies its physical state into the generic
## framework snapshot. It never writes to the body, never applies a force and
## never replaces the body's own `_integrate_forces` (see the phase rules: the
## MH-6 body stays the single physical authority).
##
## Every field carries a FieldStatus so a consumer can tell "the aircraft is
## really at rest" from "we cannot measure this on an MH-6".
##
## Coordinate convention (framework, world space): +Y up, metres, m/s, rad/s.
## `altitude` is world Y per the VehicleMotionState contract; it is NOT height
## above ground. The radar-derived AGL lives in the separate `altitude_agl`
## extension field below, because MH-6 measures it and Phase 2B will need it.

const STATUS_KEYS: Array[StringName] = [
	&"position", &"orientation", &"linear_velocity", &"angular_velocity",
	&"speed", &"altitude", &"altitude_agl", &"airspeed", &"ground_contact",
]

var body: MMTHeliBody
var input_mixer: MMTHeliInputFilterComponent
var main_rotor: MMTRotorComponent
var tail_rotor: MMTRotorComponent
var turboshaft: MMTTurboshaftComponent

## The snapshot. Reused every frame (one allocation for the adapter's lifetime).
var state: VehicleMotionState = VehicleMotionState.new()

## MH-6 extension: height above the surface under the aircraft, from the altitude
## controller's downward radar. `altitude_agl_valid` is false when the ray missed
## (over void) - in that case the controller falls back to world Y internally and
## we must NOT present that as AGL.
var altitude_agl: float = 0.0
var altitude_agl_valid: bool = false
## Radar hit flag straight from the frame, for logging.
var radar_hit: bool = false

var _status: Dictionary = {}
var _tick: int = 0


func _init() -> void:
	for key: StringName in STATUS_KEYS:
		_status[key] = MH6AdapterTypes.FieldStatus.UNAVAILABLE


## Binds to a live MH-6 body. Returns false when the body is missing or its
## production components are not wired (then every field stays UNAVAILABLE).
func bind(new_body: MMTHeliBody) -> bool:
	body = new_body
	for key: StringName in STATUS_KEYS:
		_status[key] = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	altitude_agl = 0.0
	altitude_agl_valid = false
	if body == null:
		return false
	input_mixer = body.input_mixer
	main_rotor = body.main_rotor
	tail_rotor = body.tail_rotor
	turboshaft = body.turboshaft
	_status[&"position"] = MH6AdapterTypes.FieldStatus.AVAILABLE
	_status[&"orientation"] = MH6AdapterTypes.FieldStatus.AVAILABLE
	_status[&"linear_velocity"] = MH6AdapterTypes.FieldStatus.AVAILABLE
	_status[&"angular_velocity"] = MH6AdapterTypes.FieldStatus.AVAILABLE
	_status[&"speed"] = MH6AdapterTypes.FieldStatus.DERIVED
	_status[&"altitude"] = MH6AdapterTypes.FieldStatus.AVAILABLE
	# MH-6 has no ground-contact sensor on the airframe: only the wheel vehicles
	# have `is_grounded`. Inferring contact from altitude or sink rate is exactly
	# what the phase forbids, so this stays UNAVAILABLE and false.
	_status[&"ground_contact"] = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	# The validity flag itself IS available: we know definitively that contact is
	# not measurable. Consumers must gate on it instead of reading the boolean.
	_status[&"ground_contact_valid"] = MH6AdapterTypes.FieldStatus.AVAILABLE
	# MH-6 has no air-data model. ETL inside the rotor uses hub velocity, but no
	# airspeed value is stored anywhere, so there is nothing honest to report.
	_status[&"airspeed"] = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	_status[&"altitude_agl"] = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	return true


## Samples the body. Pass the harness tick, or -1 to auto-increment.
func sample(tick: int = -1) -> VehicleMotionState:
	_tick = tick if tick >= 0 else _tick + 1
	state.clear()
	state.tick = _tick
	altitude_agl = 0.0
	altitude_agl_valid = false
	radar_hit = false
	if body == null:
		return state

	state.position = body.global_position
	state.orientation = body.global_transform.basis.get_rotation_quaternion()
	state.linear_velocity = body.linear_velocity
	state.angular_velocity = body.angular_velocity  # already world space (probe-verified)
	state.speed = state.linear_velocity.length()
	state.altitude = body.global_position.y
	state.altitude_valid = true
	state.vertical_velocity = state.linear_velocity.y
	state.airspeed = 0.0
	state.airspeed_valid = false
	state.ground_contact = false
	state.ground_contact_valid = false

	if input_mixer != null:
		var frame: MMTCFSFrame = input_mixer._frame
		radar_hit = frame.radar_hit
		if frame.radar_hit:
			altitude_agl = frame.radar_alt
			altitude_agl_valid = true
			_status[&"altitude_agl"] = MH6AdapterTypes.FieldStatus.AVAILABLE
		else:
			# Ray missed: the controller's radar_alt falls back to world Y, which
			# is not AGL. Report nothing instead of a wrong number.
			altitude_agl = 0.0
			altitude_agl_valid = false
			_status[&"altitude_agl"] = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	return state


## A detached copy of the current snapshot. The adapter reuses one instance per
## frame for zero-allocation sampling; a consumer that needs to keep a frame (for
## comparison, logging or handing to another module) must take a copy so a later
## sample cannot mutate what it is looking at.
func copy_state() -> VehicleMotionState:
	var out := VehicleMotionState.new()
	out.position = state.position
	out.orientation = state.orientation
	out.linear_velocity = state.linear_velocity
	out.angular_velocity = state.angular_velocity
	out.speed = state.speed
	out.altitude = state.altitude
	out.altitude_valid = state.altitude_valid
	out.vertical_velocity = state.vertical_velocity
	out.airspeed = state.airspeed
	out.airspeed_valid = state.airspeed_valid
	out.ground_contact = state.ground_contact
	out.ground_contact_valid = state.ground_contact_valid
	out.tick = state.tick
	return out


func field_status(key: StringName) -> int:
	return _status.get(key, MH6AdapterTypes.FieldStatus.UNAVAILABLE)


func status_map() -> Dictionary:
	var out: Dictionary = {}
	for key: StringName in _status:
		out[String(key)] = MH6AdapterTypes.status_name(_status[key])
	return out


## Rotor / engine counters. Actuator feedback is deliberately NOT part of
## VehicleMotionState (Phase 1 contract); the adapter exposes it separately so
## the shadow log can still prove the machine was really running.
func main_rotor_rpm() -> float:
	return main_rotor.rotor_rpm if main_rotor != null else 0.0


func tail_rotor_rpm() -> float:
	return tail_rotor.rotor_rpm if tail_rotor != null else 0.0


func engine_rpm() -> float:
	return turboshaft.current_rpm if turboshaft != null else 0.0


func describe() -> String:
	return "motion tick=%d pos=(%.2f,%.2f,%.2f) alt=%.2f agl=%.2f(%s) air=%s gc=%s(%s) status=%s" % [
		state.tick,
		state.position.x, state.position.y, state.position.z,
		state.altitude,
		altitude_agl, "ok" if altitude_agl_valid else "n/a",
		"ok" if state.airspeed_valid else "n/a",
		"yes" if state.ground_contact else "no",
		"known" if state.ground_contact_valid else "unknown",
		str(status_map()),
	]
