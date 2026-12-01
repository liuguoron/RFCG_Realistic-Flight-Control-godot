extends RefCounted
class_name MMTCFSPilotInput

## PilotInputProcessor (Phase 1).
##
## Owns the shaping of the raw stick signals: rate-limited smoothing for the
## cyclic axes (agility) and a heavier, independent smoothing for the pedals.
## Everything downstream consumes the smoothed values, never the raw ones, so
## the "neutral stick" decision is made from the same signal the controllers use.

## Below this magnitude on both cyclic axes the stick counts as released.
const NEUTRAL_EPS: float = 0.02

## Smoothed pitch input in [-1, 1]. Positive = stick forward (nose down).
var pitch: float = 0.0
## Smoothed roll input in [-1, 1]. Positive = stick right.
var roll: float = 0.0
## Smoothed pedal input in [-1, 1]. Positive = yaw right.
var yaw: float = 0.0


func update(raw_pitch: float, raw_roll: float, raw_yaw: float, agility: float, pedal_smooth_speed: float, dt: float) -> void:
	pitch = move_toward(pitch, raw_pitch, agility * dt)
	roll = move_toward(roll, raw_roll, agility * dt)
	yaw = move_toward(yaw, raw_yaw, pedal_smooth_speed * dt)


func is_neutral() -> bool:
	return absf(pitch) < NEUTRAL_EPS and absf(roll) < NEUTRAL_EPS


## True while the pilot is actively commanding cyclic (used to force MANUAL).
func has_cyclic_input() -> bool:
	return not is_neutral()


func reset() -> void:
	pitch = 0.0
	roll = 0.0
	yaw = 0.0
