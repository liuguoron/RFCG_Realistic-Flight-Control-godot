extends RefCounted
class_name MMTCFSMouseFlightInput

## Mouse flight input for MH-6 Mouse Flight V1.
##
## The mouse does not command the rotors or an angular rate directly: it moves a
## *target attitude* (pitch + compass heading) that the existing Phase 2 cascade
## then flies to. A/D add a bank target (hold-to-bank), W/S stay on the ordinary
## collective path. Nothing here knows about gains or cyclic - it only produces
## radians for the FCS.
##
## Two details keep the scheme predictable:
## * Relative screen deltas are accumulated and consumed exactly once per physics
##   frame, so a fast flick is never dropped and never applied twice.
## * `reset()` seeds all three targets from the attitude the aircraft actually
##   has, so switching schemes cannot snap the airframe.

## Target pitch, nose-up positive (rad).
var target_pitch_rad: float = 0.0
## Target compass heading, wrapped to [-PI, PI] (rad). 0 = -Z, +PI/2 = +X.
## Yaw is flown as a rate (see `yaw_rate_rad`), so this is telemetry only: the
## nose is never pulled back towards it.
var target_heading_rad: float = 0.0
## Yaw rate commanded by the current mouse motion (rad/s, body +Y = nose left).
## This is the yaw control signal: it follows the hand and returns to zero the
## moment the hand stops.
var yaw_rate_rad: float = 0.0
## 俯仰速率指令（弧度/秒，机体俯仰轴）。仅在 filter 的 pitch rate 模式下使用。
var pitch_rate_rad: float = 0.0
## Target bank, right positive (rad).
var target_bank_rad: float = 0.0

var _pending_px: Vector2 = Vector2.ZERO
var _bank_axis: float = 0.0
var _yaw_rate_smoothed: float = 0.0
var _pitch_rate_smoothed: float = 0.0


## Seeds every target from the live attitude and drops any queued motion.
func reset(actual_pitch: float, actual_heading: float, actual_bank: float) -> void:
	target_pitch_rad = actual_pitch
	target_heading_rad = actual_heading
	target_bank_rad = actual_bank
	_pending_px = Vector2.ZERO
	_bank_axis = 0.0
	_yaw_rate_smoothed = 0.0
	yaw_rate_rad = 0.0


## Queues one mouse motion event (pixels). Accumulates until the next `apply()`.
func accumulate_pixels(relative: Vector2) -> void:
	_pending_px += relative


## -1 = bank left, +1 = bank right. Fed from the ordinary roll actions.
func set_bank_axis(axis: float) -> void:
	_bank_axis = clampf(axis, -1.0, 1.0)


## Consumes the queued motion and slews the bank target. Call once per frame.
func apply(
	dt: float,
	yaw_sens_deg_per_100px: float,
	pitch_sens_deg_per_100px: float,
	invert_pitch: bool,
	pitch_limit_deg: float,
	max_bank_deg: float,
	bank_slew_dps: float,
	bank_return_dps: float,
	max_yaw_rate_dps: float = 60.0,
	max_pitch_rate_dps: float = 45.0
) -> void:
	# --- Yaw: rate control, not a heading target -----------------------------
	# A heading target makes the nose keep turning towards the *old* goal while
	# the hand has already moved back, which reads as "left input turns right".
	# Here the hand's velocity is the command: pixels this frame -> deg/s, then a
	# short decay so the nose stops with the hand instead of coasting.
	var instant_dps: float = 0.0
	if dt > 0.0 and _pending_px.x != 0.0:
		var deg_per_px: float = yaw_sens_deg_per_100px / 100.0
		instant_dps = -(_pending_px.x / dt) * deg_per_px
	instant_dps = clampf(instant_dps, -maxf(max_yaw_rate_dps, 1.0), maxf(max_yaw_rate_dps, 1.0))
	var blend: float = clampf(dt / 0.04, 0.0, 1.0) if dt > 0.0 else 1.0
	_yaw_rate_smoothed = lerpf(_yaw_rate_smoothed, instant_dps, blend)
	if absf(_yaw_rate_smoothed) < 0.05:
		_yaw_rate_smoothed = 0.0
	yaw_rate_rad = deg_to_rad(_yaw_rate_smoothed)

	# --- Pitch rate: same idea as yaw, for the same reason ------------------
	var instant_pdps: float = 0.0
	if dt > 0.0 and _pending_px.y != 0.0:
		var p_deg_per_px: float = pitch_sens_deg_per_100px / 100.0
		instant_pdps = -(_pending_px.y / dt) * p_deg_per_px
		if invert_pitch:
			instant_pdps = -instant_pdps
	instant_pdps = clampf(instant_pdps, -maxf(max_pitch_rate_dps, 1.0), maxf(max_pitch_rate_dps, 1.0))
	_pitch_rate_smoothed = lerpf(_pitch_rate_smoothed, instant_pdps, blend)
	if absf(_pitch_rate_smoothed) < 0.05:
		_pitch_rate_smoothed = 0.0
	pitch_rate_rad = deg_to_rad(_pitch_rate_smoothed)

	if _pending_px != Vector2.ZERO:
		var yaw_step: float = deg_to_rad(_pending_px.x * yaw_sens_deg_per_100px / 100.0)
		# Screen Y grows downwards, so a downward move must lower the nose.
		var pitch_step: float = -deg_to_rad(_pending_px.y * pitch_sens_deg_per_100px / 100.0)
		if invert_pitch:
			pitch_step = -pitch_step
		target_heading_rad += yaw_step
		var pitch_limit: float = deg_to_rad(maxf(pitch_limit_deg, 0.0))
		# The nose slides to the new target instead of snapping: a mouse flick is
		# a rate command too, which is what makes fine corrections possible.
		var step_limit: float = deg_to_rad(max_pitch_rate_dps) * dt if dt > 0.0 else absf(pitch_step)
		pitch_step = clampf(pitch_step, -step_limit, step_limit)
		target_pitch_rad = clampf(target_pitch_rad + pitch_step, -pitch_limit, pitch_limit)
		_pending_px = Vector2.ZERO

	var bank_limit: float = deg_to_rad(maxf(max_bank_deg, 0.0))
	var bank_target: float = _bank_axis * bank_limit
	var rate_dps: float = bank_slew_dps if absf(_bank_axis) > 0.01 else bank_return_dps
	if dt > 0.0:
		target_bank_rad = move_toward(target_bank_rad, bank_target, deg_to_rad(maxf(rate_dps, 0.0)) * dt)






