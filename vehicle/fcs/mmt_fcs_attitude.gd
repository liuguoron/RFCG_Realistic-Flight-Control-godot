extends RefCounted
class_name MMTCFSAttitudeController

## Attitude outer loop (Phase 2, cascaded control).
##
##   target angle -> wrapped angle error -> raw rate target -> accel-limited rate target
##
## Phase 2 changes this from the old "P term expressed directly in cyclic units"
## into a real outer loop that emits a *body angular rate* target in rad/s. The
## RateController below turns that into a normalized axis demand.
##
## Two V2.1 protections stay here, unchanged in spirit:
## * automatic target slew - a mode/velocity-loop target change is rate limited
##   so the demand cannot step in one frame;
## * automatic attitude error clamp - the automatic loops never chase an error
##   larger than `hover_attitude_err_limit_deg`.
## Both only apply to `automatic == true`; MANUAL never reaches this class.
##
## Sign convention: `pitch_rad` / `roll_rad` and the rate targets are body-frame
## angles and angular velocities (+pitch = nose up, +roll = left bank), matching
## the V2.1 telemetry. The nose-down/right-bank flip happens once, at the
## allocator seam.

## Target attitude actually used this frame, after the automatic slew (rad).
var target_pitch: float = 0.0
var target_roll: float = 0.0
## Wrapped (and, when automatic, clamped) angle error actually used (rad).
var err_pitch: float = 0.0
var err_roll: float = 0.0
## Rate target before the acceleration limiter (rad/s).
var raw_rate_target_pitch: float = 0.0
var raw_rate_target_roll: float = 0.0
## Rate target after the acceleration limiter (rad/s) - this is what the inner
## loop consumes.
var rate_target_pitch: float = 0.0
var rate_target_roll: float = 0.0

var _slewed_pitch: float = 0.0
var _slewed_roll: float = 0.0
var _prev_rate_target_pitch: float = 0.0
var _prev_rate_target_roll: float = 0.0


func compute(raw_target_pitch: float, raw_target_roll: float, f: MMTCFSFrame, cfg, automatic: bool) -> void:
	var dt: float = f.dt
	if dt <= 0.0:
		dt = 0.0

	var t_pitch: float = raw_target_pitch
	var t_roll: float = raw_target_roll
	if automatic and dt > 0.0:
		var max_step: float = deg_to_rad(cfg.auto_target_slew_deg) * dt
		t_pitch = move_toward(_slewed_pitch, t_pitch, max_step)
		t_roll = move_toward(_slewed_roll, t_roll, max_step)
	_slewed_pitch = t_pitch
	_slewed_roll = t_roll
	target_pitch = t_pitch
	target_roll = t_roll

	# Explicit angle wrap: a target that crosses +-PI must not drive the aircraft
	# the long way round.
	err_pitch = wrapf(t_pitch - f.pitch_rad, -PI, PI)
	err_roll = wrapf(t_roll - f.roll_rad, -PI, PI)

	if automatic:
		var err_limit: float = deg_to_rad(cfg.hover_attitude_err_limit_deg)
		err_pitch = clampf(err_pitch, -err_limit, err_limit)
		err_roll = clampf(err_roll, -err_limit, err_limit)

	var max_rate_p: float = deg_to_rad(cfg.max_rate_pitch_dps)
	var max_rate_r: float = deg_to_rad(cfg.max_rate_roll_dps)
	raw_rate_target_pitch = clampf(err_pitch * cfg.angle_gain_pitch, -max_rate_p, max_rate_p)
	raw_rate_target_roll = clampf(err_roll * cfg.angle_gain_roll, -max_rate_r, max_rate_r)

	if dt > 0.0:
		var accel_p: float = deg_to_rad(cfg.max_rate_accel_pitch_dps2) * dt
		var accel_r: float = deg_to_rad(cfg.max_rate_accel_roll_dps2) * dt
		rate_target_pitch = move_toward(_prev_rate_target_pitch, raw_rate_target_pitch, accel_p)
		rate_target_roll = move_toward(_prev_rate_target_roll, raw_rate_target_roll, accel_r)
	else:
		rate_target_pitch = _prev_rate_target_pitch
		rate_target_roll = _prev_rate_target_roll
	_prev_rate_target_pitch = rate_target_pitch
	_prev_rate_target_roll = rate_target_roll


## Seeds the slew state so the first automatic frame after a manual period does
## not crawl from a stale target. Also zeroes the rate target so takeover starts
## from "hold still" and grows through the acceleration limiter.
func sync_to(pitch_rad: float, roll_rad: float) -> void:
	_slewed_pitch = pitch_rad
	_slewed_roll = roll_rad
	target_pitch = pitch_rad
	target_roll = roll_rad
	_prev_rate_target_pitch = 0.0
	_prev_rate_target_roll = 0.0
	rate_target_pitch = 0.0
	rate_target_roll = 0.0


func reset() -> void:
	target_pitch = 0.0
	target_roll = 0.0
	err_pitch = 0.0
	err_roll = 0.0
	raw_rate_target_pitch = 0.0
	raw_rate_target_roll = 0.0
	rate_target_pitch = 0.0
	rate_target_roll = 0.0
	_slewed_pitch = 0.0
	_slewed_roll = 0.0
	_prev_rate_target_pitch = 0.0
	_prev_rate_target_roll = 0.0
