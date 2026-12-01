# res://vehicle/mmt_heli_input_state.gd
extends RefCounted
class_name MMTHeliInputState

# --- Analog Inputs ---

## Collective input [0, 1]. Controls the main rotor's overall lift.
## 0 = minimum lift, 1 = maximum lift.
var collective_intent: float = 0.0

## Cyclic pitch input [-1, 1]. Controls forward/backward tilt.
## Negative = pitch forward (accelerate), Positive = pitch backward (decelerate).
var cyclic_pitch_intent: float = 0.0

## Cyclic roll input [-1, 1]. Controls left/right tilt.
## Negative = roll left, Positive = roll right.
var cyclic_roll_intent: float = 0.0

## Yaw pedal input [-1, 1]. Controls nose direction.
## Negative = yaw nose left, Positive = yaw nose right.
var yaw_pedal_intent: float = 0.0

# Represents a persistent state for the engine, not a one-shot trigger.
var engine_run: bool = false

# --- Control Scheme (Mouse Flight V1) ---------------------------------------
# 0 = keyboard direct (sticks), 1 = mouse target attitude. The scheme only
# changes where the attitude target comes from; the FCS cascade is identical.
enum Scheme { KEYBOARD = 0, MOUSE = 1 }
var control_scheme: int = Scheme.KEYBOARD

## Target attitude while the mouse scheme is active (radians, body axes).
var target_pitch_rad: float = 0.0
## World compass heading the nose should point at (radians, wrapped).
var target_heading_rad: float = 0.0
## Target bank angle, driven by A/D hold-to-bank (radians, + = right roll).
var target_bank_rad: float = 0.0
## Yaw rate the mouse is asking for (rad/s, body +Y). Mouse flight flies yaw as
## a rate, so this replaces the heading target as the control input.
var yaw_rate_intent: float = 0.0
## 鼠标俯仰速率指令（弧度/秒，机体俯仰轴），仅在 pitch rate 模式下使用。
var pitch_rate_intent: float = 0.0
## 当前精度档缩放（1.0 = 正常，0.2-0.8 = 精细驾驶）。
var mouse_precision: float = 1.0

func reset() -> void:
	collective_intent   = 0.0
	cyclic_pitch_intent = 0.0
	cyclic_roll_intent  = 0.0
	yaw_pedal_intent    = 0.0
	# Ensure the engine is off in a default/reset state.
	engine_run          = false
	control_scheme      = Scheme.KEYBOARD
	target_pitch_rad    = 0.0
	target_heading_rad  = 0.0
	target_bank_rad     = 0.0
	yaw_rate_intent     = 0.0
	pitch_rate_intent   = 0.0
	mouse_precision     = 1.0




