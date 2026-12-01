extends RefCounted
class_name MMTCFSTailController

## TailController (Phase 1) - yaw / anti-torque.
##
## Split out of the filter because the yaw channel is a genuinely independent
## control system: it has its own sensor (yaw rate), its own actuator (tail
## collective, allowed to go negative) and its own feed-forward (main rotor
## torque). Mixing it into the cyclic code was the main reason the filter file
## was hard to read.

## Feed-forward term that cancels the main-rotor reaction torque.
var auto_base: float = 0.0
## Tail collective output in [min_tail_collective, max_tail_collective].
var collective: float = 0.0

var _integral: float = 0.0

## Heading hold: while the pedals are neutral the nose is held to the heading it
## had when the pedals were released. Without this the rate-only loop stops the
## rotation but never restores it, so any sideslip torque leaves a permanent
## heading offset (measured: 35 deg of drift in 10 s at 27 m/s).
var heading_target: float = 0.0
var heading_hold: bool = false
var _was_pedalling: bool = false
var _has_target: bool = false


## `rate_override` (rad/s) replaces the pedal-derived rate target when the active
## input scheme drives yaw by itself (Mouse Flight V1 heading loop). The tail
## still does the work; only the source of the command changes.
func compute(yaw_input: float, f: MMTCFSFrame, cfg, rate_override: float = NAN) -> void:
	if f.ext == null or not f.ext.has_tail_rotor:
		return

	# Yaw arm and rotor feedback come from the Phase 2C-01 snapshot: measured once
	# per frame against one body transform. The FCS no longer walks the scene tree
	# (it used to read f.heli.tail_rotor and f.heli.center_of_mass directly).
	var arm: float = f.ext.tail_arm_z
	var rpm_factor: float = f.ext.tail_rpm_ratio_squared
	auto_base = (f.main_torque / arm) / maxf(f.ext.tail_max_lift_force * rpm_factor, 1.0)

	# Expo curve on the pedals: small inputs are damped, full input keeps authority.
	var shaped_yaw: float = signf(yaw_input) * (yaw_input * yaw_input)
	var target_yaw_rate: float = -shaped_yaw * cfg.max_yaw_rate

	var overriding: bool = not is_nan(rate_override)
	if overriding:
		# External scheme owns yaw: no pedal capture, no heading freeze.
		target_yaw_rate = rate_override
		if _was_pedalling:
			_was_pedalling = false
			_has_target = false

	var pedalling: bool = absf(yaw_input) >= 0.05
	if pedalling and not overriding:
		_was_pedalling = true
		_has_target = false
	elif _was_pedalling and not overriding:
		# Pedals just released: freeze the heading we were pointing at.
		_was_pedalling = false
		heading_target = _heading_of(f)
		_has_target = true
		_integral = 0.0

	heading_hold = cfg.yaw_heading_hold and not pedalling and not overriding
	if heading_hold and not _has_target:
		heading_target = _heading_of(f)
		_has_target = true
	if heading_hold:
		var hdg_err: float = wrapf(heading_target - _heading_of(f), -PI, PI)
		var corr: float = clampf(hdg_err * cfg.yaw_heading_gain,
			-deg_to_rad(cfg.yaw_heading_rate_limit_dps), deg_to_rad(cfg.yaw_heading_rate_limit_dps))
		target_yaw_rate = corr

	var yaw_err: float = target_yaw_rate - f.local_ang_vel.y

	if absf(yaw_input) < 0.05:
		_integral = clampf(_integral + yaw_err * f.dt, -0.2, 0.2)
	else:
		_integral = 0.0

	var yaw_cmd: float = (yaw_err * cfg.yaw_p_gain) + (_integral * cfg.yaw_i_gain)
	collective = clampf(auto_base + yaw_cmd, cfg.min_tail_collective, cfg.max_tail_collective)


## Compass heading of the nose in radians, wrapped to [-PI, PI].
static func _heading_of(f: MMTCFSFrame) -> float:
	var fwd: Vector3 = -f.basis.z
	return atan2(fwd.x, fwd.z)


func reset() -> void:
	auto_base = 0.0
	collective = 0.0
	_integral = 0.0
	_was_pedalling = false
	heading_hold = false
	_has_target = false


