extends Resource
class_name VehicleActuatorChannelDef

## Phase 2C-03/2C-04 — one row of a control-allocation table.
##
## Maps ONE control-demand channel onto ONE actuator channel:
##
##     target = clamp(demand * gain + bias, output_min, output_max)
##
## The row also declares the legal range of the demand it accepts, because the
## framework deliberately does not assume [-1, 1] for every channel (the MH-6
## tail collective is allowed to go negative).
##
## `channel_id` uses the established VehicleCapabilities vocabulary
## (`channel.collective`, `channel.cyclic_pitch`, ...) so the same profile can be
## validated against a VehicleDefinition's declared channels.

## Actuator channel this row writes. VehicleCapabilities.CH_*.
@export var channel_id: StringName = &""

## Human-readable physical unit of the OUTPUT, for the frame metadata and HUD.
## Examples: "normalized collective [0,1]", "normalized cyclic [-1,1]",
## "normalized tail collective [-0.4,1]". Never left empty in a shipping profile.
@export var unit: String = ""

## One line documenting sign and meaning. Kept next to the numbers because a
## gain without a sign convention is how control bugs get shipped.
@export_multiline var description: String = ""

## Demand channel feeding this row (VehicleControlDemand.CH_*).
@export var demand_channel: StringName = &""

## Multiplier applied to the demand (normalized demand -> channel unit).
@export var gain: float = 1.0

## Added after the gain (feed-forward trim, rotor pre-cone, ...). Rarely needed.
@export var bias: float = 0.0

## Output clamp. The allocator never emits a value outside this box.
@export var output_min: float = -1.0
@export var output_max: float = 1.0

## Legal input range for the demand channel. A demand outside it is clamped with
## a saturation flag; a demand whose validity is not AVAILABLE follows
## `failure_policy` instead.
@export var demand_min: float = -1.0
@export var demand_max: float = 1.0

## What to do when the demand channel is missing or invalid.
enum FailurePolicy {
	REJECT = 0,  ## Channel is flagged invalid; the actuator must not apply a value.
	ZERO = 1,    ## Channel is commanded 0.0 (explicitly, and flagged as degraded).
	HOLD = 2,    ## Channel keeps the actuator's last applied value (flagged HOLD).
}
@export var failure_policy: FailurePolicy = FailurePolicy.REJECT

# --- KA-58 L2: multi-input mixing row ----------------------------------------
# A row that must combine several demand channels (coaxial differential
# collective: upper = Cv + k*Cy, lower = Cv - k*Cy) cannot be expressed by the
# single `demand_channel` + `gain` form. When `mix_channels` is non-empty this
# row switches to the linear form
#
#     target = clamp(bias + Σ mix_gains[i] * demand[mix_channels[i]], min, max)
#
# `demand_channel` / `gain` are then ignored, so an old single-channel profile
# keeps its exact previous arithmetic (mix_channels empty -> map()).

## Demand channels summed by this row, in `mix_gains` order.
@export var mix_channels: Array[StringName] = []

## Coefficients of the mixing row. Must be the same length as `mix_channels`.
@export var mix_gains: PackedFloat32Array = PackedFloat32Array()


func is_mix_row() -> bool:
	return not mix_channels.is_empty()


func is_valid_channel() -> bool:
	if channel_id == &"":
		return false
	if is_mix_row():
		return true
	return demand_channel != &""


## Linear combination of the demand vector. Missing / unavailable channels
## contribute 0.0 (the caller decides whether the row is usable at all), so the
## arithmetic never depends on an invented value.
## Returns [value, saturated, used_channels, missing_channels, raw].
func map_mixed(demand: VehicleControlDemand) -> Array:
	var accumulated: float = bias
	var used: Array[StringName] = []
	var missing: Array[StringName] = []
	for i in mix_channels.size():
		var channel: StringName = mix_channels[i]
		var coefficient: float = mix_gains[i] if i < mix_gains.size() else 0.0
		if demand != null and demand.is_available(channel):
			accumulated += coefficient * demand.get_channel(channel)
			used.append(channel)
		else:
			missing.append(channel)
	var value: float = clampf(accumulated, output_min, output_max)
	return [value, not is_equal_approx(accumulated, value), used, missing, accumulated]


## `target = clamp(demand * gain + bias, min, max)` with a saturation report.
## Returns [value, saturated].
func map(demand_value: float) -> Array:
	var raw: float = demand_value * gain + bias
	var value: float = clampf(raw, output_min, output_max)
	return [value, not is_equal_approx(raw, value)]
