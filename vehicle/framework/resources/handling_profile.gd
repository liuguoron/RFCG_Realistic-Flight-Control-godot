extends Resource
class_name HandlingProfile

## How the pilot's intent is shaped before it reaches the control module.
## Sensitivity, smoothing and rate limits live here - NOT in the input state
## (the MH-6 stores mouse-flight strategy fields inside MMTHeliInputState, which
## Phase 0 recorded as P0-3).

## Degrees of view/intent travel per 1000 pixels of mouse motion, matching the
## MH-6 `mouse_yaw_sensitivity` / `mouse_pitch_sensitivity` semantics so the two
## can be compared directly. x = yaw, y = pitch.
@export var look_sensitivity: Vector2 = Vector2(1.0, 1.0)

## First order smoothing time constant in seconds (0 = no smoothing).
@export var input_smoothing_s: float = 0.04

## Optional response curve applied to normalised intent. Null = linear.
@export var response_curve: Curve = null

## Maximum angular rate the shaping stage may request, degrees per second.
## x = pitch, y = yaw, z = roll.
@export var max_rate_deg: Vector3 = Vector3(60.0, 60.0, 90.0)

## Multiplier applied when the precision modifier is held.
@export var precision_scale: float = 0.5

## Intent magnitude below which the pilot counts as "hands off".
@export var neutral_eps: float = 0.02


func validate_profile() -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if input_smoothing_s < 0.0:
		problems.append(_problem("HANDLE_SMOOTHING_NEGATIVE", "%.3f" % input_smoothing_s))
	if max_rate_deg.x <= 0.0 or max_rate_deg.y <= 0.0 or max_rate_deg.z <= 0.0:
		problems.append(_problem("HANDLE_RATE_NON_POSITIVE", str(max_rate_deg)))
	if precision_scale <= 0.0 or precision_scale > 1.0:
		problems.append(_problem("HANDLE_PRECISION_RANGE", "%.3f" % precision_scale))
	if neutral_eps < 0.0 or neutral_eps >= 1.0:
		problems.append(_problem("HANDLE_NEUTRAL_RANGE", "%.3f" % neutral_eps))
	return problems


func _problem(code: String, message: String) -> Dictionary:
	return {"severity": "ERROR", "code": code, "subject": "handling_profile", "message": message}
