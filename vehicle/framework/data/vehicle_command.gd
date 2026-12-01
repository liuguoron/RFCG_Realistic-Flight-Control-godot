extends RefCounted
class_name VehicleCommand

## Player (or AI) INTENT for one vehicle, one physics frame.
##
## This is the boundary between "what the pilot wants" and "what the machinery
## does". It must never carry actuator positions: no collective, no rotor RPM,
## no "target pitch angle in degrees" - those belong to the control layer and to
## the machine-specific profiles.
##
## Frame convention (body local, matches the model): +X right, +Y up, -Z forward.
## Every axis is normalised to [-1, 1] so keyboard, mouse, gamepad and AI can all
## fill the same structure without any of them implementing flight physics.
##
## Reused every frame: call clear() instead of allocating a new instance.
## Owning side: the input layer. Read-only for control modules.

enum Source {
	KEYBOARD,
	MOUSE,
	GAMEPAD,
	AI,
	SCRIPT,
}

## Translation intent, body local: x = strafe right, y = up, z = forward is
## negative (because the model faces -Z).
var translation: Vector3 = Vector3.ZERO

## Rotation intent, body local:
##   x = pitch, positive = nose up
##   y = yaw,   positive = nose right
##   z = roll,  positive = right wing down
var rotation: Vector3 = Vector3.ZERO

## One-shot mode request (&"" = none). Control modules decide what is legal.
var mode_request: StringName = &""

## Active assist requests, e.g. &"assist.alt_hold". Refilled each frame.
var assists: Array[StringName] = []

## Precision modifier in [0.05, 1.0]; 1.0 = full authority.
var precision: float = 1.0

var source: Source = Source.KEYBOARD

## Monotonic counter so the control layer can detect a stale command.
var sequence: int = 0

## False until the owner has filled this frame; a control module must treat an
## invalid command as "no input" rather than as zeros it cannot distinguish.
var is_valid: bool = false


func clear() -> void:
	translation = Vector3.ZERO
	rotation = Vector3.ZERO
	mode_request = &""
	assists.clear()
	precision = 1.0
	source = Source.KEYBOARD
	is_valid = false


func set_axes(new_translation: Vector3, new_rotation: Vector3) -> void:
	translation = Vector3(
		clampf(new_translation.x, -1.0, 1.0),
		clampf(new_translation.y, -1.0, 1.0),
		clampf(new_translation.z, -1.0, 1.0))
	rotation = Vector3(
		clampf(new_rotation.x, -1.0, 1.0),
		clampf(new_rotation.y, -1.0, 1.0),
		clampf(new_rotation.z, -1.0, 1.0))


func is_neutral(eps: float = 0.02) -> bool:
	if translation.length() > eps or rotation.length() > eps:
		return false
	if mode_request != &"":
		return false
	if not assists.is_empty():
		return false
	return true


## Returns human readable problems; empty means valid.
func validate() -> Array[String]:
	var problems: Array[String] = []
	for axis: float in [translation.x, translation.y, translation.z,
			rotation.x, rotation.y, rotation.z]:
		if absf(axis) > 1.0:
			problems.append("axis %.3f out of [-1, 1]" % axis)
	if precision < 0.05 or precision > 1.0:
		problems.append("precision %.3f out of [0.05, 1.0]" % precision)
	if not Source.values().has(source):
		problems.append("invalid source %d" % source)
	for a: StringName in assists:
		if String(a).is_empty():
			problems.append("empty assist name")
	return problems
