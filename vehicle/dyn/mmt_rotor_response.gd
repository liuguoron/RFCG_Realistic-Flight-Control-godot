class_name MMTRotorResponse
extends RefCounted

## Lumped Rotor Thrust Response Model (Phase 3, effect A).
##
## NOTE ON THE NAME: this is deliberately NOT a rotor-inflow solver. There is no
## induced-velocity state driving the thrust; `v_i` below is a read-only estimate
## kept for the HUD/diagnostics. What this class models is only the *build-up and
## decay of the thrust magnitude* after the collective moves, as a first-order lag:
##
##     thrust_state += (demand - thrust_state) * (1 - exp(-dt / tau))
##     efficiency    = thrust_state / demand        (1.0 at steady state)
##
## A lagged momentum-theory inflow (dT driven by a delayed v_i) was tried first and
## rejected: around trim it gives dT/dv_axial > 0, which is a positive feedback on
## the vertical axis - an untrimmed hover slowly diverged (measured: -0.07 -> +3.3
## m/s over 5 s with eff pinned at 1.02). See the phase 3 report for the data.
##
## Deliberately independent of the swashplate lag (`cyclic_lag_rate`), which delays
## the thrust DIRECTION. Do not tune one to compensate the other.
##
## Steady state is untouched: `efficiency` converges to 1.0, so the trimmed hover
## collective of Phase 2 does not move. The axial-flow thrust loss stays in
## `mmt_rotor_component.gd` (`induced_loss`), i.e. the demand fed in here already
## includes it.
##
## Kept as `mmt_rotor_response.gd`; the previous working name `mmt_rotor_inflow.gd`
## wrongly suggested a full inflow model was implemented.

## Sea-level ISA density, diagnostic only (the thrust model does not use air
## density, so this is NOT exposed as a tunable on the rotor component).
const DENSITY_SEA_LEVEL: float = 1.225

var enabled: bool = false
## First-order time constant of the thrust build-up / decay (s).
var time_constant_s: float = 0.18

## Lagged thrust magnitude (N, signed like the demand).
var thrust_state: float = 0.0
## Efficiency in [0, 1.5]; 1.0 = fully developed thrust.
var efficiency: float = 1.0
## Diagnostic only: momentum-theory induced velocity implied by the lagged thrust
## at sea-level density (m/s). Not fed back into the model.
var v_i: float = 0.0

var _disc_area: float = 0.0
var _initialized: bool = false

func set_rotor_radius(radius_m: float) -> void:
	_disc_area = PI * radius_m * radius_m

func get_disc_area() -> float:
	return _disc_area

## Force the state to a known thrust (call on spawn / teleport).
func reset(thrust_demand: float) -> void:
	thrust_state = thrust_demand
	efficiency = 1.0
	_initialized = true

## Advance one physics step and return the efficiency to apply to the demand.
func update(dt: float, thrust_demand: float, axial_vel: float = 0.0) -> float:
	if not enabled:
		efficiency = 1.0
		return 1.0
	if dt <= 0.0:
		return efficiency

	if not _initialized:
		reset(thrust_demand)

	var tau: float = maxf(time_constant_s, 0.001)
	var alpha: float = 1.0 - exp(-dt / tau)
	thrust_state += (thrust_demand - thrust_state) * clampf(alpha, 0.0, 1.0)

	if absf(thrust_demand) < 1.0:
		efficiency = 1.0
	else:
		efficiency = clampf(thrust_state / thrust_demand, 0.0, 1.5)

	v_i = _induced_velocity_estimate(thrust_state, axial_vel)
	return efficiency

## Read-only diagnostic (momentum theory, sea-level density). Never influences
## thrust: the model above only lags the magnitude.
func _induced_velocity_estimate(thrust: float, axial_vel: float) -> float:
	var t: float = absf(thrust)
	if _disc_area < 0.0001 or t < 1.0:
		return 0.0
	var k: float = (2.0 * t) / (DENSITY_SEA_LEVEL * _disc_area)
	return (-axial_vel + sqrt(axial_vel * axial_vel + k)) * 0.5
