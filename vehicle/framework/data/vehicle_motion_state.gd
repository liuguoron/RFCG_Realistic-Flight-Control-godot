extends RefCounted
class_name VehicleMotionState

## Pure physical state snapshot of a vehicle, sampled from its rigid body once
## per physics step. This is the only state a control module is allowed to read.
##
## Deliberately contains NO node references: there is no `state.body`,
## no `state.main_rotor`. The MH-6 flight chain currently reads hardware through
## a frame object (`vehicle/fcs/mmt_fcs_frame.gd`, field `heli`) - that pattern
## is exactly what this contract replaces.
##
## Actuator feedback (rotor RPM, motor thrust, control surface angle) is NOT
## here on purpose: it travels in a separate feedback contract (Phase 2).
##
## Flight mode / assist state is NOT here either (Phase 1.1): that is control
## POLICY, not a physical fact, and lives in ControlRuntimeState so this object
## keeps a single writer - the body owner.
## What stays here are semantic flags the control layer legitimately needs.
##
## Reused every frame; the owner calls sample_from() then reads the fields.

## World space, metres.
var position: Vector3 = Vector3.ZERO
## World orientation. Quaternion rather than Basis to keep one unambiguous form.
var orientation: Quaternion = Quaternion.IDENTITY
## World space, m/s.
var linear_velocity: Vector3 = Vector3.ZERO
## World space, rad/s. Verified against the engine, not assumed: a body rotated
## 90 deg about +Z and given `angular_velocity = (0, 2, 0)` rotates about world
## +Y, so the property is already world space and must NOT be transformed by the
## body basis. See `tests/vehicle_framework/mh6_adapter/verify_sampling_timing.gd`.
var angular_velocity: Vector3 = Vector3.ZERO
## Cached linear_velocity.length(), m/s.
var speed: float = 0.0
## World Y in metres. Meaningless when altitude_valid is false.
var altitude: float = 0.0
var altitude_valid: bool = false
## m/s, positive up.
var vertical_velocity: float = 0.0
## m/s. Never faked: a hover bike without an air data model reports 0 and
## airspeed_valid = false, so a wing lift module can refuse to work.
var airspeed: float = 0.0
var airspeed_valid: bool = false
## True only when the body really touches the ground. A consumer MUST check
## `ground_contact_valid` before trusting the value: `false` alone means
## "not touching OR not measured", and for a vehicle without a contact sensor
## (the MH-6) it always means "not measured".
var ground_contact: bool = false
## Whether `ground_contact` is a measurement. False = unknown, not "airborne".
var ground_contact_valid: bool = false
## Physics frame counter, for staleness checks.
var tick: int = 0


## Samples a plain rigid body. Uses only generic RigidBody3D API - never a
## machine-specific script field.
func sample_from(body: RigidBody3D) -> void:
	position = body.global_position
	orientation = body.global_transform.basis.get_rotation_quaternion()
	linear_velocity = body.linear_velocity
	angular_velocity = body.angular_velocity
	speed = linear_velocity.length()
	altitude = position.y
	altitude_valid = true
	vertical_velocity = linear_velocity.y
	# A plain rigid body carries no contact information: say so instead of
	# leaving a stale flag from a previous sample.
	ground_contact = false
	ground_contact_valid = false
	tick += 1


func clear() -> void:
	position = Vector3.ZERO
	orientation = Quaternion.IDENTITY
	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO
	speed = 0.0
	altitude = 0.0
	altitude_valid = false
	vertical_velocity = 0.0
	airspeed = 0.0
	airspeed_valid = false
	ground_contact = false
	ground_contact_valid = false
	tick = 0


func set_airspeed(value_mps: float) -> void:
	airspeed = maxf(value_mps, 0.0)
	airspeed_valid = true


func is_moving(eps: float = 0.05) -> bool:
	return speed > eps


## Body-local forward vector in world space (-Z of the oriented body).
## Godot's Vector3.FORWARD is already (0, 0, -1), so no negation is applied.
func forward() -> Vector3:
	return orientation * Vector3.FORWARD


func up() -> Vector3:
	return orientation * Vector3.UP


## Heading in radians on the world XZ plane, using the same convention as the
## camera rig (`atan2(-fwd.x, -fwd.z)`), with last-valid retention when the
## airframe points near vertical. Returns NAN only when there is no usable
## direction at all.
func heading_of(last_valid: float = NAN) -> float:
	var fwd: Vector3 = forward()
	var flat := Vector2(fwd.x, fwd.z)
	if flat.length() < 0.15:
		return last_valid
	return atan2(-fwd.x, -fwd.z)
