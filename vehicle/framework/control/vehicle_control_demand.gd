extends RefCounted
class_name VehicleControlDemand

## Phase 2C-02 — the controller's output contract.
##
## A demand says WHAT the aircraft should do, never WHICH actuator does it. The
## translator from "what" to "which" is VehicleControlAllocator, and its output
## is an ActuatorCommandFrame.
##
## The channel set is deliberately small and fixed. Every value is normalized
## control effort, and the legal range of each channel is declared by the
## allocation profile — this contract does NOT assume [-1, 1] for all of them
## (the MH-6 tail channel is [-0.4, 1.0]).
##
## Sign conventions, shared by every profile (the MH-6 control law already uses
## exactly these, so the allocator adds no sign flip):
##   pitch > 0     nose-down demand
##   roll  > 0     right-bank demand
##   yaw   > 0     more tail / anti-torque thrust  (MH-6: nose LEFT)
##   vertical      absolute vertical effort, 0 = none, 1 = full
##
## Units: all four channels are NORMALIZED (dimensionless control effort). They
## are not radians, not newtons, not angular rates. A profile that needs a
## physical unit converts it through its per-channel gain.
##
## Missing data is never encoded as a zero. A channel is either AVAILABLE, or
## declared UNAVAILABLE (no producer this frame) / INVALID (producer rejected
## its own value). The allocator turns that into a frame with an explicit
## failure policy instead of silently commanding 0.
##
## MIGRATION STATUS (read before extending this contract).
##
## This is the output contract of the *current* controller, not the final
## vehicle-agnostic semantic layer. Phase 2C migrates ownership — the FCS now
## publishes a demand and the allocator turns it into actuator commands — while
## the MH-6 control law itself (altitude hold, SAS, tail trim, mouse flight) is
## intentionally kept as-is. Consequences:
##   * values are already in actuator domain (the MH-6 FCS scales cyclic by
##     max_sas_cyclic), so the MH-6 profile is a pass-through / identity map;
##   * "vertical" is collective effort, not a generic climb rate;
##   * there is no throttle channel: engine power is managed by the turboshaft's
##     own governor and start/stop state machine, which is a discrete command
##     path, not a continuous actuator.
## A future vehicle-independent demand vocabulary (climb rate, heading target,
## body-rate goals) and real multi-actuator allocation belong to a later phase.
## Do not rewrite the MH-6 control law to fit an abstraction.

## Availability of one demand channel. Mirrors the Phase 2A state convention:
## absence is a first-class value, not 0.
enum Validity {
	UNAVAILABLE = 0,  ## No producer supplied this channel this frame.
	AVAILABLE = 1,    ## Value is present and trustworthy.
	INVALID = 2,      ## A producer supplied a value and rejected it (NaN, out of range).
}

const CH_ROLL := &"roll"
const CH_PITCH := &"pitch"
const CH_YAW := &"yaw"
const CH_VERTICAL := &"vertical"
const CHANNEL_COUNT := 4

## Normalized control effort per channel. Written through set_channel() so the
## per-channel validity stays in sync; read directly by tests and the allocator.
var roll: float = 0.0
var pitch: float = 0.0
var yaw: float = 0.0
var vertical: float = 0.0

## Physics frame this demand was produced for. -1 = never stamped.
var tick: int = -1
## Free-form producer tag for diagnostics (mode name, adapter id, ...).
var source: StringName = &""

var _validity: PackedByteArray = PackedByteArray()


func _init() -> void:
	_validity.resize(CHANNEL_COUNT)
	clear()


## Index of a channel name, or -1 when the name is unknown.
static func channel_index(channel: StringName) -> int:
	match channel:
		CH_ROLL:
			return 0
		CH_PITCH:
			return 1
		CH_YAW:
			return 2
		CH_VERTICAL:
			return 3
	return -1


static func channel_names() -> Array[StringName]:
	return [CH_ROLL, CH_PITCH, CH_YAW, CH_VERTICAL]


## Clears values, validity, tick and source. Used at the start of every frame
## before the control law publishes, so a channel nobody wrote this frame reads
## UNAVAILABLE instead of inheriting last frame's number.
func clear() -> void:
	roll = 0.0
	pitch = 0.0
	yaw = 0.0
	vertical = 0.0
	tick = -1
	source = &""
	for i in CHANNEL_COUNT:
		_validity[i] = Validity.UNAVAILABLE


## Publishes one channel. Returns false (and changes nothing) for an unknown
## channel name or a non-finite value; non-finite values are recorded as
## INVALID so the failure is visible instead of becoming a silent 0.
func set_channel(channel: StringName, value: float, validity: int = Validity.AVAILABLE) -> bool:
	var index := channel_index(channel)
	if index < 0:
		return false
	if not is_finite(value):
		_write(index, 0.0)
		_validity[index] = Validity.INVALID
		return true
	_write(index, value)
	_validity[index] = validity
	return true


func get_channel(channel: StringName) -> float:
	match channel_index(channel):
		0:
			return roll
		1:
			return pitch
		2:
			return yaw
		3:
			return vertical
	return 0.0


func validity_of(channel: StringName) -> int:
	var index := channel_index(channel)
	if index < 0:
		return Validity.UNAVAILABLE
	return _validity[index]


func is_available(channel: StringName) -> bool:
	return validity_of(channel) == Validity.AVAILABLE


## Marks a channel as unavailable without touching any other channel.
func mark_unavailable(channel: StringName) -> void:
	var index := channel_index(channel)
	if index >= 0:
		_write(index, 0.0)
		_validity[index] = Validity.UNAVAILABLE


func available_count() -> int:
	var count := 0
	for i in CHANNEL_COUNT:
		if _validity[i] == Validity.AVAILABLE:
			count += 1
	return count


func has_any() -> bool:
	return available_count() > 0


## Rejects any channel whose value is non-finite, keeping the others. Returns
## the number of channels that were demoted to INVALID.
func sanitize() -> int:
	var bad := 0
	for i in CHANNEL_COUNT:
		var value := _read(i)
		if not is_finite(value):
			_write(i, 0.0)
			if _validity[i] != Validity.UNAVAILABLE:
				_validity[i] = Validity.INVALID
			bad += 1
	return bad


func describe() -> String:
	return "tick=%d source=%s roll=%.4f(%s) pitch=%.4f(%s) yaw=%.4f(%s) vertical=%.4f(%s)" % [
		tick, source,
		roll, _validity_name(_validity[0]),
		pitch, _validity_name(_validity[1]),
		yaw, _validity_name(_validity[2]),
		vertical, _validity_name(_validity[3]),
	]


static func validity_name(validity: int) -> String:
	return _validity_name(validity)


static func _validity_name(validity: int) -> String:
	match validity:
		Validity.AVAILABLE:
			return "AVAILABLE"
		Validity.INVALID:
			return "INVALID"
	return "UNAVAILABLE"


func _write(index: int, value: float) -> void:
	match index:
		0:
			roll = value
		1:
			pitch = value
		2:
			yaw = value
		3:
			vertical = value


func _read(index: int) -> float:
	match index:
		0:
			return roll
		1:
			return pitch
		2:
			return yaw
		3:
			return vertical
	return 0.0
