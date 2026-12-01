class_name MMTTranslationalLift
extends RefCounted

## Translational lift / effective translational lift (Phase 3, effect B).
##
## A rotor hovering in its own downwash wastes part of its power recirculating air.
## Once it moves through the air, the disc works against fresh air, so the same
## collective produces more thrust. This is modelled as a bounded gain on the
## thrust magnitude that grows with the IN-PLANE component of the air-relative
## velocity (the component perpendicular to the disc normal):
##
##     x      = clamp(inplane_speed / reference_speed, 0, 1)
##     shape  = smoothstep(x)                     # gentle start, saturates
##     target = 1 + max_gain * shape
##     factor -> target via a first-order filter (avoids a step when speed jumps)
##
## Steady state in hover is untouched: inplane_speed = 0 -> factor = 1.0, so the
## Phase 2 trim collective does not move. With no wind the in-plane speed equals
## the horizontal ground speed, which is why the four-direction wind test shows
## different thrust at the same ground speed: the rotor sees AIR, not ground.

var enabled: bool = false
## Airspeed at which the effect is fully developed (m/s).
var reference_speed_mps: float = 12.0
## Thrust gain at full development (0.15 = +15%).
var max_gain: float = 0.15
## Filter time constant for the gain itself (s). Keeps speed changes from
## stepping the thrust; the physical build-up is not modelled here.
var filter_tau_s: float = 0.35

## Current multiplier applied to the thrust demand (1.0 = no translational lift).
var factor: float = 1.0
## Last in-plane airspeed seen (m/s), diagnostic.
var inplane_speed: float = 0.0

var _filtered: float = 1.0
var _initialized: bool = false

## Force the state to steady flight (call on spawn / teleport).
func reset() -> void:
	factor = 1.0
	_filtered = 1.0
	inplane_speed = 0.0
	_initialized = false

func update(dt: float, inplane_mps: float) -> float:
	inplane_speed = inplane_mps
	if not enabled or dt <= 0.0:
		factor = 1.0
		return 1.0
	if not _initialized:
		_filtered = _target(inplane_mps)
		_initialized = true
	var tau: float = maxf(filter_tau_s, 0.001)
	var alpha: float = 1.0 - exp(-dt / tau)
	_filtered += (_target(inplane_mps) - _filtered) * clampf(alpha, 0.0, 1.0)
	factor = _filtered
	return factor

func _target(inplane_mps: float) -> float:
	var x: float = clampf(inplane_mps / maxf(reference_speed_mps, 0.1), 0.0, 1.0)
	var shape: float = x * x * (3.0 - 2.0 * x)  # smoothstep
	return 1.0 + max_gain * shape
