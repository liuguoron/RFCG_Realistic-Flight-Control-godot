extends RefCounted
class_name ActuatorChannelState

## One actuator channel inside an ActuatorCommandFrame: the value the allocator
## decided, plus enough provenance to explain it (which demand, was it clipped,
## was the demand even available).
##
## Instances are pooled by ActuatorCommandFrame.setup() and reused every frame;
## `reset()` returns a slot to "not written" rather than to 0.0, so "nobody wrote
## this channel" can never be mistaken for "command zero".

var channel_id: StringName = &""
var target_value: float = 0.0
var validity: int = VehicleControlDemand.Validity.UNAVAILABLE
## True when the mapping hit output_min/output_max (or the demand range).
var saturated: bool = false
## True when the allocator actually wrote this slot this frame.
var populated: bool = false
## Pre-gain demand value, kept for diagnostics only.
var demand_value: float = 0.0


func reset(new_channel_id: StringName) -> void:
	channel_id = new_channel_id
	target_value = 0.0
	validity = VehicleControlDemand.Validity.UNAVAILABLE
	saturated = false
	populated = false
	demand_value = 0.0


func write(value: float, new_validity: int, was_saturated: bool, source_value: float) -> void:
	target_value = value
	validity = new_validity
	saturated = was_saturated
	demand_value = source_value
	populated = true


func is_available() -> bool:
	return validity == VehicleControlDemand.Validity.AVAILABLE
