extends RefCounted
class_name MH6CommandAdapter

## Phase 2A - MH-6 pilot intent -> VehicleCommand (read-only).
##
## Reads what the existing MMTHeliPlayerController already published; it never
## drives the controller, never re-implements the FCS and never copies actuator
## positions into the generic command.
##
## What maps and what does not (audited against the live code):
##
##   keyboard cyclic   cyclic_pitch_intent/cyclic_roll_intent/yaw_pedal_intent
##                     -> rotation, sign-corrected (positive pitch intent means
##                     nose DOWN, the contract means nose UP).
##   mouse flight      target_pitch_rad / target_heading_rad / target_bank_rad
##                     are ABSOLUTE internal targets, not normalised intents.
##                     They are reported as SEMANTIC_GAP, never remapped.
##   collective        controls rotor lift; it is not a generic translation
##                     intent. translation stays SEMANTIC_GAP.
##   rotor RPM / FCS   power state and controller output: not intent at all.
##
## The mapping object carries per-field FieldStatus plus an Outcome, so a zero
## command can still be told apart from "we cannot express this".

## body-local sign conversions, isolated so they can be unit-tested alone
## Function: MH6 keyboard intents -> generic rotation intent.
##   in:  pitch intent (+) = nose down  | yaw (+) = nose right | roll (+) = right
##   out: rotation.x (+) = nose UP | y (+) = nose right | z (+) = right roll
static func rotation_from_keyboard(pitch_intent: float, roll_intent: float,
		yaw_intent: float) -> Vector3:
	return Vector3(
		clampf(-pitch_intent, -1.0, 1.0),
		clampf(yaw_intent, -1.0, 1.0),
		clampf(roll_intent, -1.0, 1.0))


var controller: MMTHeliPlayerController
var input_mixer: MMTHeliInputFilterComponent

var command: VehicleCommand = VehicleCommand.new()
var mapping: MH6AdapterTypes.CommandMapping = MH6AdapterTypes.CommandMapping.new()

var _sequence: int = 0
var _prev_assist_policy: int = -9999
var _prev_vertical_mode: int = -9999
var _prev_mouse_direct: int = -9999
var _prev_scheme: int = -1
var _prev_free_look: bool = false
var _prev_mode_request: StringName = &""


func bind(new_controller: MMTHeliPlayerController,
		new_mixer: MMTHeliInputFilterComponent) -> bool:
	controller = new_controller
	input_mixer = new_mixer
	_sequence = 0
	_prev_assist_policy = -9999
	_prev_vertical_mode = -9999
	_prev_mouse_direct = -9999
	_prev_scheme = -1
	_prev_free_look = false
	_prev_mode_request = &""
	return controller != null


## Produces one command frame. `tick` is only used for logging/diagnostics; the
## command itself is a per-frame snapshot. The tick is also stamped into
## `command.sequence` so a consumer can prove the command and the motion state
## belong to the same sample (`state.tick == command.sequence`).
func produce(tick: int = 0) -> MH6AdapterTypes.CommandMapping:
	_sequence += 1
	command.clear()
	mapping.command = command
	command.sequence = tick if tick > 0 else _sequence
	mapping.outcome = MH6AdapterTypes.Outcome.INVALID
	mapping.reason = ""
	mapping.mode_request_status = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	mapping.assists_status = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	mapping.translation_status = MH6AdapterTypes.FieldStatus.SEMANTIC_GAP
	mapping.rotation_status = MH6AdapterTypes.FieldStatus.SEMANTIC_GAP
	mapping.precision_status = MH6AdapterTypes.FieldStatus.UNAVAILABLE

	if controller == null:
		mapping.reason = "no MHTHeliPlayerController bound"
		return mapping
	var state := controller._input_state as MMTHeliInputState
	if state == null:
		mapping.reason = "controller has no MMTHeliInputState"
		return mapping

	mapping.source_scheme = state.control_scheme
	mapping.source_pitch_intent = state.cyclic_pitch_intent
	mapping.source_roll_intent = state.cyclic_roll_intent
	mapping.source_yaw_intent = state.yaw_pedal_intent
	mapping.source_collective_intent = state.collective_intent
	mapping.source_mouse_precision = state.mouse_precision

	# --- mode request: only driver-level selectors, never the automatic mode ---
	# `modes.mode` can change on its own (SAS -> CRUISE by speed), so a change
	# there is NOT a pilot request. assist_policy / vertical_mode /
	# mouse_uses_direct_collective / scheme only move when the pilot acts.
	var requests: Array[StringName] = _detect_mode_requests(state)
	var request: StringName = requests[0] if not requests.is_empty() else &""
	command.mode_request = request
	mapping.extra_requests.clear()
	for i: int in range(1, requests.size()):
		mapping.extra_requests.append(requests[i])
	if request != &"":
		mapping.mode_request_status = MH6AdapterTypes.FieldStatus.DERIVED

	# --- assists: the pilot's selected assists, not what happens to be engaged -
	var assists: Array[StringName] = _selected_assists(state)
	for a: StringName in assists:
		command.assists.append(a)
	if not assists.is_empty():
		mapping.assists_status = MH6AdapterTypes.FieldStatus.DERIVED


	if state.control_scheme == MMTHeliInputState.Scheme.MOUSE:
		# Mouse flight: the controller owns an absolute attitude target. There is
		# no normalised stick intent to publish.
		command.source = VehicleCommand.Source.MOUSE
		command.translation = Vector3.ZERO
		command.rotation = Vector3.ZERO
		command.precision = clampf(state.mouse_precision, 0.05, 1.0)
		mapping.precision_status = MH6AdapterTypes.FieldStatus.AVAILABLE
		mapping.rotation_status = MH6AdapterTypes.FieldStatus.SEMANTIC_GAP
		mapping.translation_status = MH6AdapterTypes.FieldStatus.SEMANTIC_GAP
		if request != &"":
			# A scheme/mode change is itself a real intent even in mouse flight.
			command.is_valid = true
			mapping.outcome = MH6AdapterTypes.Outcome.MAPPED
			mapping.reason = "mode request only; attitude target is an internal state"
		else:
			command.is_valid = false
			mapping.outcome = MH6AdapterTypes.Outcome.UNSUPPORTED
			mapping.reason = "mouse attitude target is absolute internal state (SEMANTIC_GAP)"
		return mapping

	# --- keyboard / gamepad-style sticks --------------------------------------
	command.source = VehicleCommand.Source.KEYBOARD
	command.translation = Vector3.ZERO
	command.rotation = rotation_from_keyboard(
		state.cyclic_pitch_intent, state.cyclic_roll_intent, state.yaw_pedal_intent)
	mapping.rotation_status = MH6AdapterTypes.FieldStatus.AVAILABLE
	command.precision = 1.0
	mapping.precision_status = MH6AdapterTypes.FieldStatus.UNAVAILABLE

	# `assists` is a STANDING selection (the pilot left a switch where it was),
	# not a per-frame intent, so it must not turn a centred stick into a command.
	# Otherwise every frame of level flight would be reported as "mapped input".
	#
	# The collective axis IS a per-frame intent, but the generic contract has no
	# translation channel for it: `collective_up` is an actuator order, not
	# "climb". Reporting it as IDLE would claim the pilot is doing nothing, so it
	# becomes UNSUPPORTED - real input, inexpressible meaning (Phase 2A.1).
	var has_rotation: bool = command.rotation.length() > 0.02
	var has_collective: bool = absf(state.collective_intent) > 0.02
	var suffix: String = _extra_suffix()
	if has_rotation or request != &"":
		command.is_valid = true
		mapping.outcome = MH6AdapterTypes.Outcome.MAPPED
		mapping.reason = "" if suffix.is_empty() else suffix.trim_prefix("; ")
	elif has_collective:
		command.is_valid = false
		mapping.outcome = MH6AdapterTypes.Outcome.UNSUPPORTED
		mapping.reason = "collective intent %.2f has no generic translation mapping%s" % [
			state.collective_intent, suffix]
	elif not assists.is_empty():
		command.is_valid = false
		mapping.outcome = MH6AdapterTypes.Outcome.IDLE
		mapping.reason = "sticks centred, no mode request (assist selection is standing config)%s" % suffix
	else:
		command.is_valid = false
		mapping.outcome = MH6AdapterTypes.Outcome.IDLE
		mapping.reason = "sticks centred, no mode request%s" % suffix
	return mapping


## "; also: a, b" when more than one selector moved on this frame, else "".
func _extra_suffix() -> String:
	if mapping.extra_requests.is_empty():
		return ""
	var names: PackedStringArray = PackedStringArray()
	for r: StringName in mapping.extra_requests:
		names.append(String(r))
	return "; also: %s" % ", ".join(names)


## Driver-level selector changes since the previous frame, as EXPLICIT targets in
## priority order (policy > collective > scheme > view). The first one becomes
## `command.mode_request`; the rest travel in `mapping.extra_requests` so that a
## second flip on the same physics frame is recorded instead of silently lost.
func _detect_mode_requests(state: MMTHeliInputState) -> Array[StringName]:
	var out: Array[StringName] = []
	if input_mixer != null:
		if _prev_assist_policy != -9999 and input_mixer.assist_policy != _prev_assist_policy:
			out.append(_policy_request(input_mixer.assist_policy))
		_prev_assist_policy = input_mixer.assist_policy
		if _prev_vertical_mode != -9999 and input_mixer.vertical_mode != _prev_vertical_mode:
			out.append(&"direct_collective" if input_mixer.vertical_mode == 0 \
				else &"managed_collective")
		_prev_vertical_mode = input_mixer.vertical_mode
		# Mouse flight only: V flips the collective source without touching
		# `vertical_mode`, so it needs its own tracker (Phase 2A.1).
		if _prev_mouse_direct != -9999 \
				and int(input_mixer.mouse_uses_direct_collective) != _prev_mouse_direct:
			out.append(&"direct_collective" if input_mixer.mouse_uses_direct_collective \
				else &"managed_collective")
		_prev_mouse_direct = int(input_mixer.mouse_uses_direct_collective)
	if _prev_scheme >= 0 and state.control_scheme != _prev_scheme:
		out.append(&"mouse_flight" if state.control_scheme == MMTHeliInputState.Scheme.MOUSE \
			else &"keyboard_flight")
	_prev_scheme = state.control_scheme
	var free_look: bool = controller != null and controller._free_look_active
	if free_look != _prev_free_look:
		out.append(&"free_look" if free_look else &"free_look_end")
	_prev_free_look = free_look
	_prev_mode_request = out[0] if not out.is_empty() else &""
	return out


## Policy index -> the target the pilot actually selected (0..4).
static func _policy_request(policy: int) -> StringName:
	match policy:
		0:
			return &"policy.auto"
		1:
			return &"policy.sas"
		2:
			return &"hover_assist"
		3:
			return &"cruise"
		4:
			return &"manual"
		_:
			return &"policy.unknown"


## Assists the pilot has SELECTED. Engagement is a runtime fact and lives in
## ControlRuntimeState territory, so this must not claim "engaged".
func _selected_assists(state: MMTHeliInputState) -> Array[StringName]:
	var out: Array[StringName] = []
	if input_mixer == null:
		return out
	var policy: int = input_mixer.assist_policy
	if policy == 2:   # Hover Assist
		out.append(VehicleCapabilities.ASSIST_HOVER)
	elif policy == 3: # Cruise
		out.append(VehicleCapabilities.ASSIST_SPEED_HOLD)
	if _vertical_hold_selected(state):
		out.append(VehicleCapabilities.ASSIST_ALT_HOLD)
	return out


func _vertical_hold_selected(state: MMTHeliInputState) -> bool:
	if input_mixer == null:
		return false
	if input_mixer.vertical_mode != 1:
		return false
	if state.control_scheme == MMTHeliInputState.Scheme.MOUSE \
			and input_mixer.mouse_uses_direct_collective:
		return false
	return true


func describe() -> String:
	return "command %s" % mapping.describe()
