# MMTHeliTransmissionComponent (legacy signal chain)
extends MMTDrivetrainNodeTEMP
class_name MMTHeliTransmissionComponent

## 停机诊断用：最近一次算出的同步扭矩（只读，不参与控制）。
var debug_sync_torque: float = 0.0
## 最近一次主+尾制动扭矩合计（Nm），仅诊断用。
var debug_brake_torque: float = 0.0
## 同步约束的单帧冲量（kg·m²/s，发动机基准轴），诊断用。
var debug_sync_impulse: float = 0.0
## 诊断：同步投影前后参考轴广义动量与动能、以及投影前后的转速误差/传动比。
var debug_sync_p_pre: float = 0.0
var debug_sync_p_post: float = 0.0
var debug_sync_delta_p: float = 0.0
var debug_sync_delta_p_ratio: float = 0.0
var debug_sync_energy_pre: float = 0.0
var debug_sync_energy_post: float = 0.0
var debug_sync_delta_energy: float = 0.0
var debug_sync_error_pre: float = 0.0
var debug_sync_error_post: float = 0.0
var debug_ratio_pre: float = 0.0
## 诊断：分配到主旋翼/尾桨的制动力矩（各自轴端，Nm）。
var debug_brake_inertia_used: float = 0.0
var debug_brake_main: float = 0.0
var debug_brake_tail: float = 0.0
## 诊断：刚性投影刚完成时的传动比与同步误差（尚未进入旋翼积分器）。
var debug_ratio_after_projection: float = 0.0
var debug_sync_error_after_projection: float = 0.0
## 诊断：本帧开始时（上一帧两旋翼积分结束后）的传动比与同步误差。
var debug_ratio_tick_end: float = 0.0
var debug_sync_error_tick_end: float = 0.0
## 诊断：积分后、投影前的传动比与同步误差。
var debug_ratio_before_projection: float = 0.0
var debug_sync_error_before_projection: float = 0.0
## 同步角速度误差（rad/s，发动机基准轴），诊断用。
var debug_sync_omega_err: float = 0.0
## 同步约束模式：0 = 指数阻尼冲量（可观察收敛过程），1 = 刚性投影（理想齿轮，单帧抹平）。
@export_enum("Damped Impulse", "Rigid Projection") var sync_mode: int = 1
## 同步收敛速率（1/s）：单帧消除误差比例 = 1 - exp(-sync_gain*dt)。
@export_range(1.0, 40.0, 0.5) var sync_gain: float = 10.0
## 同步过程允许的最大相对角加速度（rad/s²），用于给单帧冲量封顶。
@export_range(1.0, 200.0, 1.0) var sync_max_rel_accel_rad_s2: float = 40.0

@export_category("Connections")
@export var main_rotor: MMTRotorComponent
@export var tail_rotor: MMTRotorComponent

@export_category("Gearing")
## Main gear ratio. For every 1 revolution of the engine, the main rotor turns 1/main_gear_ratio revolutions.
@export var main_gear_ratio: float = 12.7
## Tail gear ratio. e.g., if the engine is at 6000 RPM and the tail rotor needs 2000 RPM, this should be set to 3.0.
@export var tail_gear_ratio: float = 3.0

func get_feedback_rpm(_upstream_rpm: float, _dt: float) -> float:
	# MMT Physics: Due to the massive inertia of the main rotor, its equivalent RPM 
	# (rotor RPM * gear ratio) is used as the single source of truth for the entire drivetrain's feedback RPM.
	if main_rotor:
		return main_rotor.rotor_rpm * main_gear_ratio
	return 0.0

func push_drive_torque(in_torque: float, in_inertia: float, dt: float) -> void:
	var main_drag := main_rotor.aero_drag_torque_magnitude if main_rotor else 0.0
	var tail_drag := tail_rotor.aero_drag_torque_magnitude if tail_rotor else 0.0
	var main_rpm  := main_rotor.rotor_rpm if main_rotor else 0.0
	var tail_rpm  := tail_rotor.rotor_rpm if tail_rotor else 0.0

	# 1. Calculate Drag Demand: The torque required to counteract the current drag of the rotors,
	#    with the value referred back to the engine shaft (divided by gear ratio).
	if not (is_finite(in_torque) and is_finite(in_inertia) and is_finite(dt)):
		print("[nan-tx-in] tq=%s inertia=%s dt=%s" % [in_torque, in_inertia, dt])
	var main_demand = main_drag / maxf(main_gear_ratio, 1.0)
	var tail_demand = tail_drag / maxf(tail_gear_ratio, 1.0)
	var total_drag_load = main_demand + tail_demand

	# 2. Calculate Excess Torque: The remaining torque from the engine available for acceleration.
	var excess_torque = in_torque - total_drag_load

	# 3. Calculate Equivalent Inertia: The inertia of each rotor as "seen" by the engine.
	#    Physics law: Inertia through a gearbox is I_eq = I_rotor / (GearRatio^2).
	var main_eq_inertia = (main_rotor.rotor_inertia / (main_gear_ratio ** 2)) if main_rotor else 0.0
	var tail_eq_inertia = (tail_rotor.rotor_inertia / (tail_gear_ratio ** 2)) if tail_rotor else 0.0
	var total_eq_inertia = main_eq_inertia + tail_eq_inertia

	# 4. Distribute Acceleration Torque: Allocate the excess torque based on the proportion
	#    of each component's equivalent inertia to ensure they accelerate together.
	var main_accel_share = 0.5
	var tail_accel_share = 0.5
	if total_eq_inertia > 0.001:
		main_accel_share = main_eq_inertia / total_eq_inertia
		tail_accel_share = tail_eq_inertia / total_eq_inertia

	# 5. Torsional Spring Sync: Since the rotors are separate physics bodies, they can
	#    desynchronize. This logic applies a corrective torque to simulate a rigid connection.
	# 采样点 B：本帧开始时（= 上一帧两旋翼积分结束后的状态）。
	if main_rotor and tail_rotor:
		var om_m_tick: float = main_rotor.spin_vel * main_gear_ratio
		var om_t_tick: float = tail_rotor.spin_vel * tail_gear_ratio
		debug_sync_error_tick_end = om_m_tick - om_t_tick
		debug_ratio_tick_end = absf(om_m_tick) / maxf(absf(om_t_tick), 0.000001)

	# 5. Synchronization as an exponentially damped impulse constraint.
	#    Both rotors are referred to the engine shaft, so the correction removes a
	#    fraction (1 - exp(-k*dt)) of the speed error per frame instead of a fixed
	#    proportional gain. The fraction scales with dt, so the convergence in real
	#    time is identical at 30/60/120 FPS, and the impulse is capped by a maximum
	#    relative synchronization acceleration.
	debug_sync_torque = 0.0
	debug_sync_impulse = 0.0
	debug_sync_omega_err = 0.0
	var sync_torque: float = 0.0
	if main_rotor and tail_rotor and dt > 0.0:
		var omega_m: float = main_rotor.spin_vel * main_gear_ratio
		var omega_t: float = tail_rotor.spin_vel * tail_gear_ratio
		var omega_err: float = omega_m - omega_t
		debug_sync_omega_err = omega_err
		var inertia_sum: float = main_eq_inertia + tail_eq_inertia
		if inertia_sum > 0.000001:
			var reduced_inertia: float = main_eq_inertia * tail_eq_inertia / inertia_sum
			var correction: float = 0.0
			if sync_mode == 1:
				# 刚性投影：一次把相对转速完全抹平（冲量大小正好使两侧到同一参考轴转速，
				# 因此角动量守恒），不依赖人为放大的增益。
				correction = 1.0
			else:
				correction = 1.0 - exp(-maxf(sync_gain, 0.0) * dt)
			var sync_impulse: float = reduced_inertia * omega_err * correction
			if sync_mode != 1:
				var max_impulse: float = reduced_inertia * sync_max_rel_accel_rad_s2 * dt
				sync_impulse = clampf(sync_impulse, -max_impulse, max_impulse)
			debug_sync_impulse = sync_impulse
			sync_torque = sync_impulse / dt
			# 投影差分：只在同步这一步内计算，不跨越外部力矩积分器。
			var m_total: float = main_rotor.rotor_inertia + main_rotor.drivetrain_inertia
			var t_total: float = tail_rotor.rotor_inertia + tail_rotor.drivetrain_inertia
			var i_m_ref: float = m_total / (main_gear_ratio ** 2)
			var i_t_ref: float = t_total / (tail_gear_ratio ** 2)
			debug_sync_p_pre = i_m_ref * omega_m + i_t_ref * omega_t
			var omega_m_post: float = omega_m - sync_impulse / maxf(i_m_ref, 0.000001)
			var omega_t_post: float = omega_t + sync_impulse / maxf(i_t_ref, 0.000001)
			debug_sync_p_post = i_m_ref * omega_m_post + i_t_ref * omega_t_post
			debug_sync_delta_p = debug_sync_p_post - debug_sync_p_pre
			debug_sync_delta_p_ratio = debug_sync_delta_p / maxf(absf(debug_sync_p_pre), 0.000001)
			debug_sync_energy_pre = 0.5 * i_m_ref * omega_m * omega_m + 0.5 * i_t_ref * omega_t * omega_t
			debug_sync_energy_post = 0.5 * i_m_ref * omega_m_post * omega_m_post + 0.5 * i_t_ref * omega_t_post * omega_t_post
			debug_sync_delta_energy = debug_sync_energy_post - debug_sync_energy_pre
			debug_sync_error_pre = omega_err
			debug_sync_error_post = omega_m_post - omega_t_post
			# 采样点 A：刚性投影刚完成（尚未进入旋翼积分器）。
			debug_ratio_after_projection = absf(omega_m_post) / maxf(absf(omega_t_post), 0.000001)
			debug_sync_error_after_projection = debug_sync_error_post
			debug_ratio_pre = main_rpm / maxf(tail_rpm, 0.001)
	debug_sync_torque = sync_torque

	# 6. Calculate Final Torque for each rotor:
	#    (Drag Demand + Acceleration Share +/- Sync Torque) * Gear Ratio
	# 刚性模式：同步已由积分后的速度投影保证，这里绝不能再下发等效扭矩，
	# 否则等于“直接投影 + 延迟同步”双重修正。
	var sync_term: float = 0.0 if sync_mode == 1 else sync_torque
	var final_main_torque = (main_demand + excess_torque * main_accel_share - sync_term) * main_gear_ratio
	var final_tail_torque = (tail_demand + excess_torque * tail_accel_share + sync_term) * tail_gear_ratio

	# 7. Distribute upstream engine inertia only. The rotors' own inertia and the
	#    main/tail synchronization stay active regardless of clutch state: with the
	#    freewheel released the engine drops out of the inertia model, the gearbox
	#    still ties the two rotors together.
	var upstream_inertia := maxf(in_inertia, 0.0)
	var main_in_inertia := 0.0
	var tail_in_inertia := 0.0
	if upstream_inertia >= 0.001:
		main_in_inertia = upstream_inertia * main_accel_share * (main_gear_ratio ** 2)
		tail_in_inertia = upstream_inertia * tail_accel_share * (tail_gear_ratio ** 2)

	if not (is_finite(final_main_torque) and is_finite(final_tail_torque) and is_finite(main_in_inertia) and is_finite(tail_in_inertia)):
		print("[nan-tx-mid] mtq=%s ttq=%s mi=%s ti=%s share=%s/%s eq=%s upstream=%s" % [final_main_torque, final_tail_torque, main_in_inertia, tail_in_inertia, main_accel_share, tail_accel_share, total_eq_inertia, upstream_inertia])
	if main_rotor:
		main_rotor.push_drive_torque(final_main_torque, main_in_inertia, dt)
	if tail_rotor:
		tail_rotor.push_drive_torque(final_tail_torque, tail_in_inertia, dt)
	if main_rotor and not is_finite(main_rotor.spin_vel):
		print("[nan-after-push] main=%s mq=%s mi=%s" % [main_rotor.spin_vel, final_main_torque, main_in_inertia])
	if tail_rotor and not is_finite(tail_rotor.spin_vel):
		print("[nan-after-push] tail=%s tq=%s ti=%s" % [tail_rotor.spin_vel, final_tail_torque, tail_in_inertia])

## Mechanical rotor brake, allocated here from one engine-side demand so both
## rotors decelerate together through the gearbox. Torque is split by the
## downstream equivalent inertia and capped so it can never reverse a rotor.
## 统一低速停止：主/尾旋翼必须在同一时刻整体停住，不允许各自吸附零速。
## 设定后锁定 STOPPED，只有明确启动（engine_off 变假）才解除。
@export var rotor_stop_threshold_rpm: float = 1.0
@export var rotor_restart_threshold_rpm: float = 3.0
var rotors_stopped: bool = false

func update_stop_state(engine_off: bool, brake_active: bool) -> void:
	if main_rotor == null or tail_rotor == null:
		return
	if rotors_stopped:
		if not engine_off:
			rotors_stopped = false
		return
	if not engine_off or not brake_active:
		return
	# 用统一参考轴判断，避免两边 RPM 各算各的。
	var rpm_ref: float = absf(main_rotor.spin_vel * main_gear_ratio) * 9.5493
	if rpm_ref <= rotor_stop_threshold_rpm:
		main_rotor.spin_vel = 0.0
		tail_rotor.spin_vel = 0.0
		main_rotor.brake_torque = 0.0
		tail_rotor.brake_torque = 0.0
		rotors_stopped = true

func apply_rotor_brake(max_decel_rad_s2: float, dt: float, debug_out: bool = false) -> void:
	if dt <= 0.0:
		return
	var main_I: float = main_rotor.effective_total_inertia if main_rotor and main_rotor.effective_total_inertia > 0.01 else ((main_rotor.rotor_inertia + main_rotor.drivetrain_inertia) if main_rotor else 0.0)
	var tail_I: float = tail_rotor.effective_total_inertia if tail_rotor and tail_rotor.effective_total_inertia > 0.01 else ((tail_rotor.rotor_inertia + tail_rotor.drivetrain_inertia) if tail_rotor else 0.0)
	var total_I: float = main_I + tail_I
	if total_I <= 0.001:
		return
	# `max_decel_rad_s2` 定义为“主旋翼轴端”的角减速度。刚性共轴要求两轴在参考轴上
	# 同步减速，因此先在参考轴换算，再按齿轮比把力矩分回各自的轴端：
	#     alpha_ref = G_m * alpha_main
	#     T_i       = I_i * alpha_ref / G_i
	# 不能各自用自己轴端的 I*alpha，否则投影时尾桨会拖慢主旋翼。
	var alpha_main: float = maxf(max_decel_rad_s2, 0.0)
	var alpha_ref: float = main_gear_ratio * alpha_main
	var t_main: float = 0.0
	var t_tail: float = 0.0
	if main_rotor and absf(main_rotor.spin_vel) > 0.0001:
		t_main = clampf(main_I * alpha_ref / main_gear_ratio, 0.0, main_I * absf(main_rotor.spin_vel) / dt)
	if tail_rotor and absf(tail_rotor.spin_vel) > 0.0001:
		t_tail = clampf(tail_I * alpha_ref / tail_gear_ratio, 0.0, tail_I * absf(tail_rotor.spin_vel) / dt)
	if main_rotor:
		main_rotor.brake_torque = t_main
	if tail_rotor:
		tail_rotor.brake_torque = t_tail
	debug_brake_main = t_main
	debug_brake_tail = t_tail
	if main_rotor:
		main_rotor.debug_brake_inertia_used = main_I
		main_rotor.debug_inertia_mismatch = absf(main_I - main_rotor.debug_integrator_inertia_used)
	debug_brake_inertia_used = main_I
	if debug_out:
		debug_brake_torque = t_main + t_tail

func release_rotor_brake() -> void:
	if main_rotor:
		main_rotor.brake_torque = 0.0
	if tail_rotor:
		tail_rotor.brake_torque = 0.0
	debug_brake_torque = 0.0

## 积分后刚性投影：两个旋翼都完成本帧外部力矩积分后调用，直接把角速度投影到
## 同一参考轴转速。纯运动学约束，不使用扭矩，因此与帧率无关。
func project_velocities() -> void:
	if main_rotor == null or tail_rotor == null:
		return
	if rotors_stopped:
		main_rotor.spin_vel = 0.0
		tail_rotor.spin_vel = 0.0
		debug_ratio_after_projection = 1.0
		debug_sync_error_after_projection = 0.0
		return
	var gm: float = main_gear_ratio
	var gt: float = tail_gear_ratio
	if gm <= 0.000001 or gt <= 0.000001:
		return
	var im_axis: float = main_rotor.debug_total_inertia if main_rotor.debug_total_inertia > 0.0 else main_rotor.rotor_inertia + main_rotor.drivetrain_inertia
	var it_axis: float = tail_rotor.debug_total_inertia if tail_rotor.debug_total_inertia > 0.0 else tail_rotor.rotor_inertia + tail_rotor.drivetrain_inertia
	var im_ref: float = im_axis / (gm * gm)
	var it_ref: float = it_axis / (gt * gt)
	var inertia_sum: float = im_ref + it_ref
	if inertia_sum <= 0.000001:
		return
	var wm_ref: float = main_rotor.spin_vel * gm
	var wt_ref: float = tail_rotor.spin_vel * gt
	debug_sync_error_before_projection = wm_ref - wt_ref
	debug_ratio_before_projection = absf(wm_ref) / maxf(absf(wt_ref), 0.000001)
	debug_sync_p_pre = im_ref * wm_ref + it_ref * wt_ref
	debug_sync_energy_pre = 0.5 * im_ref * wm_ref * wm_ref + 0.5 * it_ref * wt_ref * wt_ref
	var omega_ref: float = (im_ref * wm_ref + it_ref * wt_ref) / inertia_sum
	main_rotor.spin_vel = omega_ref / gm
	tail_rotor.spin_vel = omega_ref / gt
	debug_sync_p_post = im_ref * (main_rotor.spin_vel * gm) + it_ref * (tail_rotor.spin_vel * gt)
	debug_sync_delta_p = debug_sync_p_post - debug_sync_p_pre
	debug_sync_delta_p_ratio = debug_sync_delta_p / maxf(absf(debug_sync_p_pre), 0.000001)
	debug_sync_energy_post = 0.5 * im_ref * (main_rotor.spin_vel * gm) ** 2 + 0.5 * it_ref * (tail_rotor.spin_vel * gt) ** 2
	debug_sync_delta_energy = debug_sync_energy_post - debug_sync_energy_pre
	debug_sync_error_after_projection = main_rotor.spin_vel * gm - tail_rotor.spin_vel * gt
	debug_ratio_after_projection = absf(main_rotor.spin_vel * gm) / maxf(absf(tail_rotor.spin_vel * gt), 0.000001)
	debug_sync_impulse = im_ref * debug_sync_error_before_projection

func get_debug_info() -> Dictionary:
	var mr_rpm = main_rotor.rotor_rpm if main_rotor else 0.0
	var tr_rpm = tail_rotor.rotor_rpm if tail_rotor else 0.0
	return {
		"main_rotor_rpm" : mr_rpm,
		"tail_rotor_rpm" : tr_rpm,
		"main_gear_ratio": main_gear_ratio,
		"tail_gear_ratio": tail_gear_ratio,
	}














