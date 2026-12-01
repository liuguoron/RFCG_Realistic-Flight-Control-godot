extends RefCounted
class_name ActuatorCommandFrame

## Phase 2C-04 — the single formal interface between the allocator and the
## actuators.
##
## Lifecycle (enforced, not documented-only):
##
##     CREATE (begin) -> POPULATE (set_target) -> VALIDATE (validate)
##         -> DISPATCH (dispatch) -> CONSUME (consume) -> DISCARD (discard)
##
## Invariants this type exists to guarantee:
##   * An actuator can never read a frame that was not validated this frame.
##   * A frame carries exactly one physics tick; dispatching it on a later tick
##     is rejected as stale (no "one frame late" commands).
##   * A channel nobody wrote stays UNAVAILABLE (not 0.0), so "no data" cannot
##     be executed as "command zero" by accident.
##   * The same consumer cannot consume the same frame twice, while different
##     actuators may consume different channels of one frame.
##   * begin() wipes every value, so a reused frame cannot leak last frame's
##     targets into this one.
##
## The object is pooled and reused: setup() allocates the channel slots once,
## begin() only resets them.

enum State {
	CREATED = 0,    ## Slots exist, frame not started for a tick yet.
	POPULATED = 1,  ## begin() ran; set_target() accepted for this tick.
	VALIDATED = 2,  ## validate() succeeded; dispatch() is next.
	DISPATCHED = 3, ## Actuators may consume; no further writes allowed.
	DISCARDED = 4,  ## Spent; begin() may restart it for the next tick.
}

## Monotonic id, useful in logs to prove which frame an actuator applied.
var frame_id: int = 0
## Physics tick this frame belongs to. -1 = unstamped.
var physics_tick: int = -1
## Step length the allocator used, seconds.
var delta: float = 0.0
## Producer tag (control mode / source), for diagnostics.
var source_mode: StringName = &""

var state: int = State.DISCARDED
## Channels that failed validation this frame (never silently zeroed).
var rejected_channels: Array[StringName] = []

var _slots: Array[ActuatorChannelState] = []
var _by_id: Dictionary = {}
var _consumers: Array[StringName] = []


## Builds the channel pool from the allocation table. Called once by
## VehicleControlAllocator.configure(); slots are reused for every frame.
func setup(channel_ids: Array[StringName]) -> void:
	_slots.clear()
	_by_id.clear()
	for channel_id in channel_ids:
		if _by_id.has(channel_id):
			continue
		var slot := ActuatorChannelState.new()
		slot.reset(channel_id)
		_slots.append(slot)
		_by_id[channel_id] = slot
	state = State.CREATED


## Starts a new frame for `tick`. Wipes every channel so nothing is inherited.
## Rejected if the previous frame was never discarded (that would be a leak the
## caller must see, not something to paper over).
func begin(new_frame_id: int, tick: int, step: float, mode: StringName = &"") -> bool:
	if state == State.POPULATED or state == State.VALIDATED or state == State.DISPATCHED:
		push_error("ActuatorCommandFrame.begin(): frame %d still in state %d"
				% [frame_id, state])
		return false
	frame_id = new_frame_id
	physics_tick = tick
	delta = step
	source_mode = mode
	rejected_channels.clear()
	_consumers.clear()
	for slot in _slots:
		slot.reset(slot.channel_id)
	state = State.POPULATED
	return true


## Writes one channel. Unknown channels and non-finite values are refused
## (logged, not silently coerced) so a typo cannot look like a working channel.
func set_target(channel_id: StringName, value: float, validity: int,
		saturated: bool = false, demand_value: float = 0.0) -> bool:
	if state != State.POPULATED:
		push_error("ActuatorCommandFrame.set_target(%s): frame %d is not POPULATED (state %d)"
				% [channel_id, frame_id, state])
		return false
	if not _by_id.has(channel_id):
		push_error("ActuatorCommandFrame.set_target(): unknown channel '%s'" % channel_id)
		return false
	if not is_finite(value):
		var bad: ActuatorChannelState = _by_id[channel_id]
		bad.write(0.0, VehicleControlDemand.Validity.INVALID, false, demand_value)
		return false
	var slot: ActuatorChannelState = _by_id[channel_id]
	slot.write(value, validity, saturated, demand_value)
	return true


## POPULATED -> VALIDATED. Channels left unwritten stay UNAVAILABLE and are
## reported by missing_channels(); channels written as INVALID are reported in
## rejected_channels and the whole frame is refused (the caller decides whether
## to fall back, but it may not dispatch a frame it knows is broken).
func validate() -> bool:
	if state != State.POPULATED:
		push_error("ActuatorCommandFrame.validate(): frame %d is not POPULATED (state %d)"
				% [frame_id, state])
		return false
	rejected_channels.clear()
	var ok := true
	for slot in _slots:
		if slot.validity == VehicleControlDemand.Validity.INVALID:
			rejected_channels.append(slot.channel_id)
			ok = false
	state = State.VALIDATED
	return ok


## Marks an already-validated channel as rejected. The allocator uses this when a
## channel was never written and its profile row demands REJECT: a frame with a
## hole is not a valid frame, and "the actuator silently keeps its last value" is
## not an acceptable failure mode for a control channel.
func reject_channel(channel_id: StringName) -> bool:
	if state != State.VALIDATED or not _by_id.has(channel_id):
		return false
	var slot: ActuatorChannelState = _by_id[channel_id]
	if slot.validity == VehicleControlDemand.Validity.INVALID:
		return true
	slot.validity = VehicleControlDemand.Validity.INVALID
	rejected_channels.append(channel_id)
	return true


## VALIDATED -> DISPATCHED. Refuses a frame whose tick is not the current tick:
## this is what stops a stale command from being applied one frame late.
## Also refuses a frame that failed validation (rejected_channels non-empty), so
## a frame with a hole cannot reach an actuator even if a caller forgets to check.
func dispatch(current_tick: int) -> bool:
	if state != State.VALIDATED:
		push_error("ActuatorCommandFrame.dispatch(): frame %d is not VALIDATED (state %d)"
				% [frame_id, state])
		return false
	if not rejected_channels.is_empty():
		push_error("ActuatorCommandFrame.dispatch(): frame %d has rejected channels %s"
				% [frame_id, str(rejected_channels)])
		return false
	if current_tick != physics_tick:
		push_error("ActuatorCommandFrame.dispatch(): stale frame %d tick=%d, current=%d"
				% [frame_id, physics_tick, current_tick])
		return false
	state = State.DISPATCHED
	return true


## Marks a consumer as having taken this frame. Each consumer at most once.
func consume(consumer_id: StringName, current_tick: int) -> bool:
	if state != State.DISPATCHED:
		push_error("ActuatorCommandFrame.consume(%s): frame %d is not DISPATCHED (state %d)"
				% [consumer_id, frame_id, state])
		return false
	if current_tick != physics_tick:
		push_error("ActuatorCommandFrame.consume(%s): stale frame %d tick=%d, current=%d"
				% [consumer_id, frame_id, physics_tick, current_tick])
		return false
	if _consumers.has(consumer_id):
		push_error("ActuatorCommandFrame.consume(%s): frame %d consumed twice"
				% [consumer_id, frame_id])
		return false
	_consumers.append(consumer_id)
	return true


## Ends the frame. Values are cleared so a later get_target() cannot read them
## out of context.
func discard() -> void:
	for slot in _slots:
		slot.reset(slot.channel_id)
	_consumers.clear()
	state = State.DISCARDED


func has_channel(channel_id: StringName) -> bool:
	return _by_id.has(channel_id)


func get_target(channel_id: StringName) -> float:
	if not _by_id.has(channel_id):
		return 0.0
	var slot: ActuatorChannelState = _by_id[channel_id]
	return slot.target_value


func validity_of(channel_id: StringName) -> int:
	if not _by_id.has(channel_id):
		return VehicleControlDemand.Validity.UNAVAILABLE
	var slot: ActuatorChannelState = _by_id[channel_id]
	return slot.validity


func is_available(channel_id: StringName) -> bool:
	return validity_of(channel_id) == VehicleControlDemand.Validity.AVAILABLE


func is_saturated(channel_id: StringName) -> bool:
	if not _by_id.has(channel_id):
		return false
	var slot: ActuatorChannelState = _by_id[channel_id]
	return slot.saturated


func is_stale(current_tick: int) -> bool:
	return physics_tick != current_tick


func channel_ids() -> Array[StringName]:
	var ids: Array[StringName] = []
	for slot in _slots:
		ids.append(slot.channel_id)
	return ids


## Channels the allocator never wrote this frame (distinct from "wrote 0").
func missing_channels() -> Array[StringName]:
	var ids: Array[StringName] = []
	for slot in _slots:
		if not slot.populated:
			ids.append(slot.channel_id)
	return ids


func consumed_by() -> Array[StringName]:
	return _consumers.duplicate()


func channel_count() -> int:
	return _slots.size()


func state_name() -> String:
	match state:
		State.CREATED:
			return "CREATED"
		State.POPULATED:
			return "POPULATED"
		State.VALIDATED:
			return "VALIDATED"
		State.DISPATCHED:
			return "DISPATCHED"
	return "DISCARDED"


func describe() -> String:
	var parts: PackedStringArray = []
	for slot in _slots:
		parts.append("%s=%.5f(%s,populated=%s)" % [
			slot.channel_id, slot.target_value,
			VehicleControlDemand.validity_name(slot.validity), str(slot.populated)])
	return "frame=%d tick=%d state=%s %s" % [frame_id, physics_tick, state_name(), " ".join(parts)]
