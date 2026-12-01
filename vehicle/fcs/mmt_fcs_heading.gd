extends RefCounted
class_name MMTCFSHeadingController

## Heading outer loop for MH-6 Mouse Flight V1.
##
##   heading error -> target yaw rate -> the existing tail controller
##
## This is the *only* new loop the mouse scheme adds. Pitch and roll keep using
## the Phase 2 attitude + rate cascade, so the airframe's dynamics are untouched;
## the tail rotor still does the work, it just receives a rate command that comes
## from a heading error instead of from the pedals.
##
## The error is wrapped, so a target one degree past +-180 cannot make the
## aircraft spin the long way round.

## Wrapped heading error actually used this frame (rad).
var heading_error_rad: float = 0.0
## Acceleration-limited target yaw rate handed to the tail controller (rad/s).
var rate_target: float = 0.0

var _prev_rate: float = 0.0


## Compass heading of a body basis: 0 = -Z, +PI/2 = +X.
static func heading_of(basis: Basis) -> float:
	var forward: Vector3 = -basis.z
	return atan2(forward.x, -forward.z)


func compute(
	target_heading: float,
	actual_heading: float,
	gain: float,
	max_rate_dps: float,
	max_accel_dps2: float,
	dt: float
) -> float:
	heading_error_rad = wrapf(target_heading - actual_heading, -PI, PI)
	var max_rate: float = deg_to_rad(maxf(max_rate_dps, 0.0))
	# A positive heading error means the nose must swing right (towards +X). In
	# Godot a positive rotation about +Y turns the nose to the *left*, so the
	# commanded body rate is the negated turn - the same convention the pedals
	# already use (yaw_right -> negative target rate).
	var turn: float = clampf(heading_error_rad * gain, -max_rate, max_rate)
	var raw: float = -turn
	if dt > 0.0:
		var step: float = deg_to_rad(maxf(max_accel_dps2, 0.0)) * dt
		rate_target = move_toward(_prev_rate, raw, step)
	else:
		rate_target = _prev_rate
	_prev_rate = rate_target
	return rate_target


## Drops the acceleration state and starts from "hold still".
func reset() -> void:
	heading_error_rad = 0.0
	rate_target = 0.0
	_prev_rate = 0.0
