extends RefCounted
class_name MMTCFSRateController

## Body-rate inner loop (Phase 2).
##
##   rate target [rad/s] --(+ measured, filtered rate)--> P + I + D + FF
##                       --> normalized axis demand [-limit, +limit]
##
## This replaces the V2.1 "P term + damping" stage. The V2.1 damping term
## (`att_d_gain * omega`) is not needed any more: a P term on the *rate error*
## already closes the loop around the measured body rate, which is what that
## damping term was approximating.
##
## Conventions
## -----------
## * Inputs are body angular velocities in rad/s: +pitch = nose up, +roll = left
##   bank (same as the frame and the HUD).
## * Outputs are in DEMAND space: +pitch = nose-down demand, +roll = right-bank
##   demand, i.e. already in the sign the MH-6 allocator expects. The flip lives
##   in `_to_demand()` so the arithmetic below reads naturally in body axes.
## * `Kp` is normalized demand per rad/s. `Kd` acts on the derivative of the
##   *measurement* (never on the error) so a rate-target step cannot produce a
##   derivative kick, and the derivative itself is low-pass filtered.
## * The rate target is acceleration-limited here, in one place only, so the
##   angle loop and the mode logic cannot each apply their own ramp.

## --- Outputs ---------------------------------------------------------------
var demand_pitch: float = 0.0
var demand_roll: float = 0.0
var pitch_saturated: bool = false
var roll_saturated: bool = false

## --- Terms (demand space, they add up to `demand`) -------------------------
var p_term_pitch: float = 0.0
var i_term_pitch: float = 0.0
var d_term_pitch: float = 0.0
var ff_term_pitch: float = 0.0
var p_term_roll: float = 0.0
var i_term_roll: float = 0.0
var d_term_roll: float = 0.0
var ff_term_roll: float = 0.0
var total_pitch: float = 0.0
var total_roll: float = 0.0

## --- Telemetry -------------------------------------------------------------
var rate_cmd_pitch: float = 0.0          # rate target after the accel limiter
var rate_cmd_roll: float = 0.0
var rate_err_pitch: float = 0.0          # demand-space error actually used
var rate_err_roll: float = 0.0
var measured_rate_pitch: float = 0.0     # raw, rad/s (body convention)
var measured_rate_roll: float = 0.0
var filtered_rate_pitch: float = 0.0     # filtered, rad/s (body convention)
var filtered_rate_roll: float = 0.0
var integrator_pitch: float = 0.0        # demand contribution, clamped
var integrator_roll: float = 0.0

var _prev_cmd_pitch: float = 0.0
var _prev_cmd_roll: float = 0.0
var _filt_pitch: float = 0.0
var _filt_roll: float = 0.0
var _filt_prev_pitch: float = 0.0
var _filt_prev_roll: float = 0.0
var _dfilt_pitch: float = 0.0
var _dfilt_roll: float = 0.0
var _have_filter: bool = false
var _integral_pitch: float = 0.0
var _integral_roll: float = 0.0


func compute(rate_target_pitch: float, rate_target_roll: float, f: MMTCFSFrame, cfg) -> void:
	measured_rate_pitch = f.local_ang_vel.x
	measured_rate_roll = f.local_ang_vel.z

	var dt: float = f.dt
	var dt_ok: bool = dt > 0.0001 and dt <= float(cfg.rate_dt_max)

	# --- target acceleration limit -----------------------------------------
	if dt_ok:
		_prev_cmd_pitch = move_toward(_prev_cmd_pitch, rate_target_pitch,
			deg_to_rad(float(cfg.max_rate_accel_pitch_dps2)) * dt)
		_prev_cmd_roll = move_toward(_prev_cmd_roll, rate_target_roll,
			deg_to_rad(float(cfg.max_rate_accel_roll_dps2)) * dt)
	else:
		_prev_cmd_pitch = rate_target_pitch
		_prev_cmd_roll = rate_target_roll
	rate_cmd_pitch = _prev_cmd_pitch
	rate_cmd_roll = _prev_cmd_roll

	# --- measurement filter + derivative -----------------------------------
	if not _have_filter:
		_filt_pitch = measured_rate_pitch
		_filt_roll = measured_rate_roll
		_filt_prev_pitch = measured_rate_pitch
		_filt_prev_roll = measured_rate_roll
		_dfilt_pitch = 0.0
		_dfilt_roll = 0.0
		_have_filter = true
	elif dt_ok:
		var a_p: float = _filter_alpha(dt, cfg.rate_filter_hz_pitch)
		var a_r: float = _filter_alpha(dt, cfg.rate_filter_hz_roll)
		_filt_pitch += a_p * (measured_rate_pitch - _filt_pitch)
		_filt_roll += a_r * (measured_rate_roll - _filt_roll)
		# Derivative of the measurement, then low-passed again so 60 Hz noise
		# does not reach the actuator.
		var d_raw_p: float = (_filt_pitch - _filt_prev_pitch) / dt
		var d_raw_r: float = (_filt_roll - _filt_prev_roll) / dt
		_dfilt_pitch += a_p * (d_raw_p - _dfilt_pitch)
		_dfilt_roll += a_r * (d_raw_r - _dfilt_roll)
		_filt_prev_pitch = _filt_pitch
		_filt_prev_roll = _filt_roll
	filtered_rate_pitch = _filt_pitch
	filtered_rate_roll = _filt_roll

	# --- terms ---------------------------------------------------------------
	var want_p: float = -rate_cmd_pitch     # body -> demand convention
	var want_r: float = -rate_cmd_roll
	var meas_p: float = -_filt_pitch
	var meas_r: float = -_filt_roll
	rate_err_pitch = want_p - meas_p
	rate_err_roll = want_r - meas_r

	p_term_pitch = float(cfg.rate_kp_pitch) * rate_err_pitch
	p_term_roll = float(cfg.rate_kp_roll) * rate_err_roll
	ff_term_pitch = float(cfg.rate_ff_pitch) * want_p
	ff_term_roll = float(cfg.rate_ff_roll) * want_r
	d_term_pitch = -float(cfg.rate_kd_pitch) * _dfilt_pitch
	d_term_roll = -float(cfg.rate_kd_roll) * _dfilt_roll

	var limit: float = maxf(0.01, float(cfg.rate_axis_limit))
	var integ_limit: float = absf(float(cfg.rate_integral_limit))

	var pre_p: float = p_term_pitch + ff_term_pitch + d_term_pitch + _integral_pitch
	var pre_r: float = p_term_roll + ff_term_roll + d_term_roll + _integral_roll

	# --- integral with anti-windup -----------------------------------------
	if dt_ok:
		var may_p: bool = not (absf(pre_p) > limit and signf(rate_err_pitch) == signf(pre_p))
		var may_r: bool = not (absf(pre_r) > limit and signf(rate_err_roll) == signf(pre_r))
		if may_p:
			_integral_pitch += float(cfg.rate_ki_pitch) * rate_err_pitch * dt
			_integral_pitch = clampf(_integral_pitch, -integ_limit, integ_limit)
		if may_r:
			_integral_roll += float(cfg.rate_ki_roll) * rate_err_roll * dt
			_integral_roll = clampf(_integral_roll, -integ_limit, integ_limit)
	integrator_pitch = _integral_pitch
	integrator_roll = _integral_roll
	i_term_pitch = _integral_pitch
	i_term_roll = _integral_roll

	total_pitch = pre_p
	total_roll = pre_r
	demand_pitch = clampf(total_pitch, -limit, limit)
	demand_roll = clampf(total_roll, -limit, limit)
	pitch_saturated = absf(total_pitch) > limit
	roll_saturated = absf(total_roll) > limit


## MANUAL: direct control. The stick becomes the axis demand; the PID state is
## kept out of the way (integral cleared, filters tracking the live measurement)
## so handing control back to an automatic mode is bump-free.
func compute_manual(stick_pitch: float, stick_roll: float, f: MMTCFSFrame, cfg) -> void:
	var scale: float = float(cfg.manual_cyclic_scale)
	demand_pitch = clampf(stick_pitch * scale, -1.0, 1.0)
	demand_roll = clampf(stick_roll * scale, -1.0, 1.0)
	pitch_saturated = absf(stick_pitch * scale) > 1.0
	roll_saturated = absf(stick_roll * scale) > 1.0

	_integral_pitch = 0.0
	_integral_roll = 0.0
	i_term_pitch = 0.0
	i_term_roll = 0.0
	p_term_pitch = demand_pitch
	p_term_roll = demand_roll
	d_term_pitch = 0.0
	d_term_roll = 0.0
	ff_term_pitch = 0.0
	ff_term_roll = 0.0
	total_pitch = demand_pitch
	total_roll = demand_roll

	# Keep the filters glued to the live rate so `compute()` resumes cleanly.
	measured_rate_pitch = f.local_ang_vel.x
	measured_rate_roll = f.local_ang_vel.z
	_filt_pitch = measured_rate_pitch
	_filt_roll = measured_rate_roll
	_filt_prev_pitch = measured_rate_pitch
	_filt_prev_roll = measured_rate_roll
	_dfilt_pitch = 0.0
	_dfilt_roll = 0.0
	_have_filter = true
	filtered_rate_pitch = _filt_pitch
	filtered_rate_roll = _filt_roll
	rate_cmd_pitch = 0.0
	rate_cmd_roll = 0.0
	_prev_cmd_pitch = 0.0
	_prev_cmd_roll = 0.0
	rate_err_pitch = 0.0
	rate_err_roll = 0.0
	integrator_pitch = 0.0
	integrator_roll = 0.0


## Re-arms the inner loop without a transient: filters start at the *measured*
## rate and the integrator starts empty.
func reset(measured_pitch: float = 0.0, measured_roll: float = 0.0) -> void:
	demand_pitch = 0.0
	demand_roll = 0.0
	p_term_pitch = 0.0
	p_term_roll = 0.0
	i_term_pitch = 0.0
	i_term_roll = 0.0
	d_term_pitch = 0.0
	d_term_roll = 0.0
	ff_term_pitch = 0.0
	ff_term_roll = 0.0
	total_pitch = 0.0
	total_roll = 0.0
	pitch_saturated = false
	roll_saturated = false
	rate_cmd_pitch = 0.0
	rate_cmd_roll = 0.0
	rate_err_pitch = 0.0
	rate_err_roll = 0.0
	_prev_cmd_pitch = 0.0
	_prev_cmd_roll = 0.0
	_integral_pitch = 0.0
	_integral_roll = 0.0
	integrator_pitch = 0.0
	integrator_roll = 0.0
	_filt_pitch = measured_pitch
	_filt_roll = measured_roll
	_filt_prev_pitch = measured_pitch
	_filt_prev_roll = measured_roll
	_dfilt_pitch = 0.0
	_dfilt_roll = 0.0
	measured_rate_pitch = measured_pitch
	measured_rate_roll = measured_roll
	filtered_rate_pitch = measured_pitch
	filtered_rate_roll = measured_roll
	_have_filter = true


## One-pole low-pass coefficient from a cutoff in Hz and the real dt.
func _filter_alpha(dt: float, cutoff_hz: float) -> float:
	var fc: float = maxf(0.01, cutoff_hz)
	var tau: float = 1.0 / (TAU * fc)
	return clampf(dt / (tau + dt), 0.0, 1.0)
