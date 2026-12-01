extends RefCounted
class_name ControlRuntimeState

## Control-layer state, owned and written EXCLUSIVELY by the control module.
##
## Why this is not inside VehicleMotionState: VehicleMotionState is a physical
## FACT sampled from the rigid body (position, velocity, altitude). Flight mode,
## active assists and controller internals are POLICY - a decision the control
## module made, not something the body knows. Mixing the two would mean two
## writers on one object, and the control layer could overwrite physics data it
## is only supposed to read. Phase 1.1 split them.
##
## Update discipline: write on CHANGE, not every frame. This object is read by
## the HUD, the assist pipeline and tests; it is not part of the force path.
##
## NOT sampled from the body. NOT referenced by any module spec.

## Semantic mode of the control module (&"" = unspecified / boot).
var flight_mode: StringName = &""
## Which control module produced this state.
var control_module_id: StringName = &""
## assist module id -> semantic state (e.g. &"engaged", &"standby").
## Only changed entities are written, so the dictionary stays tiny.
var assist_states: Dictionary = {}
## Physics frame counter of the last write, for staleness checks.
var tick: int = 0


func clear() -> void:
	flight_mode = &""
	control_module_id = &""
	assist_states.clear()
	tick = 0


func set_mode(mode: StringName, module_id: StringName = &"", frame: int = -1) -> void:
	flight_mode = mode
	if module_id != &"":
		control_module_id = module_id
	if frame >= 0:
		tick = frame


func set_assist(assist_id: StringName, state: StringName, frame: int = -1) -> void:
	assist_states[assist_id] = state
	if frame >= 0:
		tick = frame


func assist_state(assist_id: StringName) -> StringName:
	return StringName(str(assist_states.get(assist_id, &"")))


func is_assist_engaged(assist_id: StringName) -> bool:
	return assist_state(assist_id) == &"engaged"


func active_assists() -> Array[StringName]:
	var out: Array[StringName] = []
	for key: Variant in assist_states.keys():
		out.append(StringName(str(key)))
	return out


func describe() -> String:
	return "mode=%s control=%s assists=%d" % [flight_mode, control_module_id, assist_states.size()]
