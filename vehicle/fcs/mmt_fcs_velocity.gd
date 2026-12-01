extends RefCounted
class_name MMTCFSVelocityController

## VelocityController (V2.1) - horizontal velocity -> attitude target.
##
## Two distinct jobs live here, and the point is that they are no longer blended
## together:
##
## * HOVER_ASSIST: a proportional (+slow integral) velocity loop that asks for
##   bank / pitch to *remove* horizontal drift. Gains are axis-specific because
##   the roll axis has far more inertia per unit of cyclic authority.
## * CRUISE: no velocity correction at all. Trim bank + the pitch the aircraft had
##   when cruise was entered, so forward inertia and the trimmed flight path are
##   both preserved.
##
## V2.1: HOVER_ASSIST authority no longer fades out with speed. The old
## `hover_blend` made the loop silently lose 100% of its authority at
## `hover_engage_speed`, which blurred the line between HOVER_ASSIST and CRUISE
## and meant a pilot who explicitly selected HOVER_ASSIST kept less correction the
## faster they drifted. What bounds the loop now is the attitude target clamp, not
## the mode name or the speed.
##
## The approach flare is an explicit overlay on HOVER_ASSIST (the filter decides
## whether flare is authorised at all; see auto_flare_enabled / assist_policy).

## Pitch target for this frame (rad). Written for every mode.
var target_pitch: float = 0.0
## Roll target for this frame (rad).
var target_roll: float = 0.0
## Trim bank that cancels the tail-rotor side force (rad).
var tt_roll_ff: float = 0.0
## Status string for the HUD.
var status: String = ""
## Fraction of the outer-loop gain actually applied this frame (0..1). Kept as an
## explicit, reported quantity so a HUD/CSV reader can tell "the loop is doing
## nothing" from "the loop is saturating".
var authority: float = 0.0

var _drift_integral: Vector2 = Vector2.ZERO


func reset_integrator() -> void:
	_drift_integral = Vector2.ZERO


## `cruise_pitch` is the trim pitch captured by the mode manager when CRUISE was
## entered (rad). It is ignored by the other branches.
func compute(f: MMTCFSFrame, cfg, mode: int, cruise_pitch: float) -> void:
	tt_roll_ff = _translating_tendency_trim(f, cfg)

	if f.is_flaring:
		# --- Approach flare: brake hard, but keep every bound of the hover loop.
		var vel_p: float = cfg.vel_p_gain * lerpf(1.0, cfg.flare_brake_multiplier, f.flare_blend)
		var roll_p: float = cfg.hover_roll_vel_p_gain * lerpf(1.0, cfg.flare_brake_multiplier, f.flare_blend)
		_integrate_drift(f, cfg)
		target_roll = tt_roll_ff + _roll_vel_term(f.local_vel.x, roll_p, cfg) + (_drift_integral.x * cfg.vel_i_gain)
		target_pitch = _pitch_vel_term(f.local_vel.z, vel_p, cfg) + (-_drift_integral.y * cfg.vel_i_gain)
		status = "AUTO-FLARE"
		authority = 1.0

	elif mode == MMTCFSModeManager.Mode.CRUISE:
		# No drift correction: keep the trim attitude, only trim the tail rotor.
		_drift_integral = Vector2.ZERO
		target_roll = tt_roll_ff
		target_pitch = cruise_pitch
		status = "CRUISE"
		authority = 0.0

	else:
		# --- Hover assist: damp horizontal drift at full authority.
		_integrate_drift(f, cfg)
		target_roll = tt_roll_ff + _roll_vel_term(f.local_vel.x, cfg.hover_roll_vel_p_gain, cfg) + (_drift_integral.x * cfg.vel_i_gain)
		target_pitch = _pitch_vel_term(f.local_vel.z, cfg.vel_p_gain, cfg) + (-_drift_integral.y * cfg.vel_i_gain)
		status = "STABLE HOVER" if f.speed_mag < 0.5 else "AUTO-DECELERATION"
		authority = 1.0

	# The automatic target is a velocity command, not an attitude command: bound
	# it to a flyable band before it reaches the attitude loop. The nose-down side
	# needs its own, much tighter limit - that is what used to let a 4 m/s
	# backward drift command a -33 deg dive.
	target_pitch = clampf(target_pitch, -deg_to_rad(cfg.auto_pitch_down_limit_deg), deg_to_rad(cfg.max_pitch_deg))

	if cfg.tail_strike_protection:
		var alt_above_skids: float = maxf(0.0, f.current_alt - 1.0)
		if alt_above_skids < 10.0:
			var safe_pitch_deg: float = lerpf(2.0, cfg.max_pitch_deg, alt_above_skids / 10.0)
			target_pitch = minf(target_pitch, deg_to_rad(safe_pitch_deg))


func _integrate_drift(f: MMTCFSFrame, cfg) -> void:
	_drift_integral.x = clampf(_drift_integral.x + f.local_vel.x * f.dt, -0.15, 0.15)
	_drift_integral.y = clampf(_drift_integral.y + f.local_vel.z * f.dt, -0.15, 0.15)


func _translating_tendency_trim(f: MMTCFSFrame, cfg) -> float:
	if not cfg.enable_translating_tendency_comp or f.ext == null or not f.ext.has_tail_rotor:
		return 0.0
	return asin(clampf((f.main_torque / f.ext.tail_arm_z) / (f.ext.mass * 9.8), -0.2, 0.2))


## Lateral velocity command for the roll axis. The gain fades out inside the
## deadband (instead of subtracting it) so full authority is kept just outside.
func _roll_vel_term(vel_x: float, gain: float, cfg) -> float:
	var band: float = cfg.hover_roll_vel_deadband
	if band <= 0.0:
		return vel_x * gain
	var fade: float = clampf((absf(vel_x) - band) / band, 0.0, 1.0)
	return vel_x * gain * fade


## Longitudinal counterpart of _roll_vel_term. Returns the pitch target the outer
## velocity loop asks for: nose up when drifting forward (brake), nose down when
## drifting backwards (rebuild speed). The deadband fades the term out around zero
## so the residual reverse drift after a deceleration cannot command a dive.
func _pitch_vel_term(vel_z: float, gain: float, cfg) -> float:
	var band: float = cfg.auto_pitch_vel_deadband
	if band <= 0.0:
		return -vel_z * gain
	var fade: float = clampf((absf(vel_z) - band) / band, 0.0, 1.0)
	return -vel_z * gain * fade
