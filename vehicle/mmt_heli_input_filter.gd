extends Node
class_name MMTHeliInputFilterComponent

## MH-6 Flight Control V2 - Phase 1 facade.
##
## This node used to contain the whole flight-control law in one 426-line
## function. Phase 1 keeps the same aircraft behaviour and the same public API
## (process_inputs / apply_to_rotors / get_debug_info) but splits the law into
## single-responsibility modules under res://vehicle/fcs/:
##
##   MMTCFSPilotInput        stick shaping (smoothing, neutral detection)
##   MMTCFSModeManager       MANUAL / SAS / HOVER ASSIST / CRUISE
##   MMTCFSAltitudeController radar + collective / vertical speed
##   MMTCFSTailController     yaw / anti-torque
##   MMTCFSVelocityController horizontal velocity -> attitude target
##   MMTCFSAttitudeController attitude target -> rate demand
##   MMTCFSRateController     rate demand -> cyclic output
##
## Data flow per physics frame:
##
##   inputs -> frame -> [altitude] [tail] [modes] -> [velocity] -> [attitude]
##           -> [rate] -> cyclic / collective -> rotors
##
## All tunables stay on this node (Inspector, scene overrides unchanged).

#region Exports
## 高度保持总开关，关闭后只用手动总距。
@export_category("Tactical Fly-By-Wire (FBW)")
## 高度保持总开关，关闭后只用手动总距。
@export var enable_altitude_hold: bool = true

@export_group("Flight Modes")
## Released-stick behaviour. AUTO = hover assist when slow, cruise when fast
## (the legacy behaviour). The other entries force one mode for testing;
## 辅助策略：Auto/SAS/Hover Assist/Cruise/Manual 手动指定。
@export_enum("Auto", "SAS", "Hover Assist", "Cruise", "Manual") var assist_policy: int = 0
## 是否允许用按键循环切换辅助策略。
@export var enable_mode_toggle_key: bool = true
## 循环切换辅助策略的输入动作名。
@export var action_toggle_assist: String = "toggle_assist"

@export_group("Manual Override")
## 每秒总距增加量（1.0 = 1 秒走满全行程）。
@export var col_spool_up_speed: float = 3.0
## 每秒总距减少量。
@export var col_spool_down_speed: float = 5.0
## 近地时收掉总距，让机体落地而不是悬着。
@export var ground_suction: bool = true

@export_group("Approach & Auto-Flare")
## 自动拉平，仅在辅助策略为 AUTO 时启用。
@export var auto_flare_enabled: bool = true
## 拉平时给目标高度额外加的高度（米）。
@export var flare_safety_alt: float = 8.0
## 拉平期间速度环增益倍数，越大刹车越狠。
@export var flare_brake_multiplier: float = 1.8

@export_group("Radar Altimeter & Smart Landing")
## 雷达测距射线最大长度（米）。
@export var radar_ray_length: float = 75.0
## Distance between the radar ray origin (the rigid body origin) and the bottom
## of the skids. It is subtracted from the raycast hit distance, so a value that
## is too large makes the autopilot believe it is closer to the ground than it
## really is - the ground-suction lock would then cut collective while hovering
## 雷达发射点到滑橇底部的距离（米），从测距值中扣除。
@export var radar_offset: float = 0.06
## 刹车时允许的最大减速度（g）。
@export var max_braking_g: float = 1.5
## 安全接地速度（米/秒），超过则告警。
@export var safe_touchdown_vel: float = 2.0
## Impact threat at which the HUD starts warning about a hard landing. 1.0 means
## "the required deceleration exactly equals the airframe limit". This is a
## warning only: the collective stays fully under the pilot's control and no
## 撞击威胁告警阈值，1.0 = 所需减速度等于机体极限。
@export_range(0.8, 2.0) var recovery_threat_threshold: float = 1.25

@export_group("Auto-Brake & Hover")
## 参考转速下维持悬停的总距配平值。
@export var hover_base_collective: float = 0.65
## 垂直速度误差到总距的比例项（P）。
@export var alt_vel_p_gain: float = 0.35
## 垂直速度到总距的阻尼项（D）。
@export var alt_vel_d_gain: float = 0.15
## 高度保持下滑曲线激进程度，越大进近越陡。
@export_range(1.0, 5.0) var braking_aggression: float = 3.5
## 高度保持允许的最大爬升率（米/秒）。
@export var max_climb_rate: float = 20.0
## 高度保持允许的最大下降率（米/秒）。
@export var max_descent_rate: float = 35.0

## 摇杆输入的平滑速度（1/秒）。
@export_category("Attitude & Stability Augmentation (SCAS)")
## 自动引导可给出的最大俯仰角，手动摇杆不受限。
@export var max_pitch_deg: float = 25.0
## 自动引导可给出的最大横滚角。
@export var max_roll_deg: float = 25.0
## 摇杆输入平滑速度（1/秒）。
@export var input_agility: float = 12.0
## LEGACY (Phase 1 single-loop PD). Not read by the Phase 2 cascade; kept only so
## the existing scene serialisation stays valid. Hidden from the Inspector so the
## numbers are not mistaken for live tuning knobs.
# LEGACY: Retained for serialized scene compatibility.
# Not used by the V2 cascaded flight controller.
## 旧参数，V2 串级控制器不再读取。
@export_storage var att_p_gain: float = 4.4
## 旧参数，V2 串级控制器不再读取。
@export_storage var att_d_gain: float = 0.8
## 旧参数，V2 串级控制器不再读取。
@export_storage var roll_att_d_gain: float = 1.4
## 周期变距输出上限，1.0 为满行程。
@export var max_sas_cyclic: float = 0.85
## Fraction of the cyclic authority MANUAL mode may use. MANUAL is direct
## control (no attitude loop, no damping), so this is the only thing that keeps a
## MANUAL 模式可用的周期变距权限比例。
@export var manual_cyclic_scale: float = 0.8
## Slew rate (deg/s) applied to the automatic hover / levelling attitude target.
## Without it the target jumps in a single frame the moment the stick is released
## (manual attitude -> velocity-loop attitude, seen as a ~40 deg step), which
## 自动姿态目标的最大变化率（度/秒）。
@export var auto_target_slew_deg: float = 90.0
## Limits how much attitude error the automatic loops are allowed to chase in a
## single frame. Without it a mode switch can hand the SCAS a 40 deg error,
## 自动模式下喂给姿态环的误差限幅（度）。
@export var hover_attitude_err_limit_deg: float = 8.0

# --- Phase 2: cascaded attitude -> body-rate control --------------------------
@export_group("Attitude Outer Loop / Pitch")
## 俯仰外环：角度误差到角速度目标的增益（1/秒）。
@export var angle_gain_pitch: float = 4.4
## 俯仰外环：角速度目标上限（度/秒）。
@export var max_rate_pitch_dps: float = 60.0
## 俯仰外环：角速度目标变化率上限（度/秒²）。
@export var max_rate_accel_pitch_dps2: float = 180.0

@export_group("Attitude Outer Loop / Roll")
## 横滚外环：坡度误差到角速度目标的增益（1/秒）。
@export var angle_gain_roll: float = 4.4
## 横滚外环：角速度目标上限（度/秒）。
@export var max_rate_roll_dps: float = 90.0
## 横滚外环：角速度目标变化率上限（度/秒²）。
@export var max_rate_accel_roll_dps2: float = 270.0

@export_group("Rate Inner Loop / Pitch")
## 俯仰内环：角速度误差比例项（P）。
@export var rate_kp_pitch: float = 2.0
## 俯仰内环：角速度误差积分项（I）。
@export var rate_ki_pitch: float = 0.5
## 俯仰内环：实测角速度微分阻尼（D）。
@export var rate_kd_pitch: float = 0.0
## 俯仰内环：角速度目标前馈。
@export var rate_ff_pitch: float = 0.0

@export_group("Rate Inner Loop / Roll")
## 横滚内环：角速度误差比例项（P）。
@export var rate_kp_roll: float = 2.0
## 横滚内环：角速度误差积分项（I）。
@export var rate_ki_roll: float = 0.5
## 横滚内环：实测角速度微分阻尼（D）。
@export var rate_kd_roll: float = 0.0
## 横滚内环：角速度目标前馈。
@export var rate_ff_roll: float = 0.0

@export_group("Rate Filters & Limits")
## 俯仰角速度测量低通截止频率（赫兹）。
@export var rate_filter_hz_pitch: float = 12.0
## 横滚角速度测量低通截止频率（赫兹）。
@export var rate_filter_hz_roll: float = 12.0
## 内环积分限幅。
@export var rate_integral_limit: float = 0.35
## 内环输出的归一化上限。
@export var rate_axis_limit: float = 1.0
## 内环积分的最大步长保护（秒），超过则跳过积分。
@export var rate_dt_max: float = 0.1

@export_group("Ground Proximity & Auto Hover")
## 摇杆回中后是否自动抑制水平漂移。
@export var enable_auto_hover: bool = true
## 超过该速度（米/秒）由悬停辅助切到巡航保持。
@export var hover_engage_speed: float = 12.0
## 近地限制抬头角，防止尾桨触地。
@export var tail_strike_protection: bool = true
## 漂移速度到俯仰目标的增益（速度外环）。
@export var vel_p_gain: float = 0.08
## Lateral (roll axis) counterpart of vel_p_gain. A pure P velocity loop must bank
## the airframe to brake, and it is still banked when the drift reaches zero, so a
## high gain here turns every release into a 4-5 s sway. The roll axis therefore
## 横滚速度外环增益（1/秒），越低越不摆。
@export var hover_roll_vel_p_gain: float = 0.04
## Lateral velocity deadband (m/s) for the outer roll loop: inside this band the
## proportional term fades out so residual drift cannot keep exciting the sway.
## 横滚速度外环死区（米/秒）。
@export var hover_roll_vel_deadband: float = 0.15
## Longitudinal velocity deadband (m/s) for the outer pitch loop. After a pull-up
## the aircraft keeps drifting backwards for a moment; without a deadband that
## small reverse flow is read as "pitch nose down and accelerate forward", which is
## 俯仰速度外环死区（米/秒）。
@export var auto_pitch_vel_deadband: float = 0.3
## Nose-down limit (deg) for the automatic attitude target produced by the velocity
## loop. The loop had no bound on the nose-down side at all (only the nose-up side
## is protected by tail_strike_protection), so a few m/s of backward drift could ask
## 自动引导允许的最大低头角（度）。
@export var auto_pitch_down_limit_deg: float = 8.0
## 漂移速度误差积分增益（速度外环 I）。
@export var vel_i_gain: float = 0.02
## 是否补偿平飞时的抬头趋势。
@export var enable_translating_tendency_comp: bool = true

## 尾桨环：偏航角速度误差的积分项（I）。
@export_category("Yaw Control System")
## 脚舵偏航角速度上限（弧度/秒）。
@export var max_yaw_rate: float = 1.0
## 尾桨环：偏航角速度误差比例项（P）。
@export var yaw_p_gain: float = 0.8
## 尾桨环：偏航角速度误差积分项（I）。
@export var yaw_i_gain: float = 0.3
## 尾桨总距下限（负值 = 反向推力）。
@export var min_tail_collective: float = -0.4
## 尾桨总距上限。
@export var max_tail_collective: float = 1.0
## 尾桨踏板输入的平滑速度（1/秒）。
@export var pedal_smooth_speed: float = 2.5
## Hold the nose on the heading it had when the pedals were released. Off = pure
## rate damping: the aircraft stops rotating but a sideslip torque will still walk
## 松舵后是否保持航向（默认关闭 = 仅阻尼偏航率）。
@export var yaw_heading_hold: bool = false
## 航向保持增益（1/秒）。
@export_range(0.05, 2.0, 0.05) var yaw_heading_gain: float = 0.6
## 航向保持的偏航角速度上限（度/秒）。
@export_range(2.0, 40.0, 1.0) var yaw_heading_rate_limit_dps: float = 20.0
#endregion

@export_group("Collective Lever (Direct)")
## 垂直控制策略：0 = 直接总距（W/S 就是总距手柄，高度由推力/姿态/重力自然决定），
## 1 = 高度保持（原有 ALT_HOLD，会主动修总距）。
@export_enum("Direct Collective", "Altitude Hold") var vertical_mode: int = 1
## 鼠标驾驶是否强制使用直接总距（方案 B 的默认行为）。
@export var mouse_uses_direct_collective: bool = true
## 鼠标模式下切换"直接总距 / 高度保持"的按键（默认 V）。
@export var mouse_vertical_toggle_key: Key = KEY_V
## 总距手柄的最小/最大位置（0-1）。
@export_range(0.0, 1.0, 0.01) var collective_min: float = 0.0
@export_range(0.0, 1.0, 0.01) var collective_max: float = 1.0
## W/S 每秒推动手柄的比例（1.0 = 1 秒推满全程）。
@export_range(0.05, 1.0, 0.01) var collective_adjust_rate: float = 0.35
## 精度档下每秒推动手柄的比例。
@export_range(0.02, 0.5, 0.01) var collective_precision_adjust_rate: float = 0.12
## 参考悬停总距（仅初始化、HUD 标记与调试参考，不做强制锁定）。
var hover_collective_trim: float = 0.658
## 自动学习悬停总距：稳定悬停时把参考值慢慢拉到当前实际总距，所以不同机体、
## 不同载荷都会自己找到真正的平衡点（比手填 0.55 靠谱）。
@export var auto_learn_trim: bool = true
## 悬停参考点附近的软死区半宽（0.04 = ±4%）。区内推杆变慢，方便停在悬停点，
## 但不会把输出锁死——这是"更容易找到平衡"，不是"不产生推力变化"。
@export_range(0.0, 0.20, 0.01) var collective_trim_deadband: float = 0.04
## 软死区内的推杆速度比例（0.25 = 只剩四分之一）。
@export_range(0.05, 1.0, 0.05) var collective_deadband_rate_scale: float = 0.25
#endregion

@export_group("Mouse Flight (V1)")
## How hard a mouse heading target is chased (1/s). This is the heading loop's
## only proportional gain; it sits *outside* the tail controller, which keeps
## 鼠标航向环增益（1/秒），仅遥测模式下不使用。
@export_range(0.2, 6.0, 0.1) var mouse_heading_gain: float = 3.0
## Ceiling on the yaw rate the mouse can command (deg/s). The hand's speed is
## 鼠标可指令的偏航角速度上限（度/秒）。
@export_range(20.0, 240.0, 5.0) var mouse_yaw_rate_limit_dps: float = 60.0
## 鼠标航向环角速度上限（度/秒）。
@export_range(10.0, 120.0, 5.0) var mouse_heading_rate_limit_dps: float = 60.0
## 鼠标航向环角速度变化率上限（度/秒²）。
@export_range(20.0, 600.0, 10.0) var mouse_heading_rate_accel_dps2: float = 150.0
## 速率制下允许的俯仰角上限（度）；到达该角度后同方向的速率指令被清零。
@export_range(10.0, 60.0, 1.0) var mouse_pitch_rate_limit_deg: float = 45.0
## 接近俯仰限位前这么多度内，按比例收窄同方向的速率指令（度）。
## 反方向永远不打折。目的：让机体带着"已经收油"的状态抵达限位，
## 而不是满舵撞上去再靠惯性冲过头——后者会让机头在限位附近来回抖。
@export_range(0.0, 20.0, 0.5) var mouse_pitch_limit_taper_deg: float = 6.0
## 合成推力倾角上限（度）：鼠标驾驶时，机体姿态与周期变距合起来的推力指向，
## 不允许偏离垂直方向超过这个角度。它才是"一推就窜"的真正闸门。
@export_range(3.0, 45.0, 0.5) var max_thrust_tilt_deg: float = 12.0
## 俯仰是否也用速率制（鼠标动才转、停下即停）。关掉则回到"目标姿态"制。
@export var mouse_pitch_rate_mode: bool = true
#endregion

# --- Modules ------------------------------------------------------------------
var pilot_input: MMTCFSPilotInput = MMTCFSPilotInput.new()
var modes: MMTCFSModeManager = MMTCFSModeManager.new()
var altitude: MMTCFSAltitudeController = MMTCFSAltitudeController.new()
var tail: MMTCFSTailController = MMTCFSTailController.new()
var velocity: MMTCFSVelocityController = MMTCFSVelocityController.new()
var attitude: MMTCFSAttitudeController = MMTCFSAttitudeController.new()
var rate: MMTCFSRateController = MMTCFSRateController.new()
var heading: MMTCFSHeadingController = MMTCFSHeadingController.new()
var allocator: MMTMH6ControlAllocator = MMTMH6ControlAllocator.new()
var axis_demand: MMTCFSAxisDemand = MMTCFSAxisDemand.new()

var _frame: MMTCFSFrame = MMTCFSFrame.new()

## Phase 2C-02 output: what the control law wants, in normalized control space.
## The body owner reads this after process_inputs() and allocates it onto the
## actuators. Reused every frame; cleared and republished each time so a channel
## with no producer reads UNAVAILABLE instead of last frame's value.
var demand: VehicleControlDemand = VehicleControlDemand.new()

## TEST HOOK - tests/fcs only. When enabled, the inner loop is fed these rate
## targets instead of the attitude outer loop, so a single axis can be stepped
## without any attitude/mode interaction. Never enabled by gameplay code.
var test_rate_hook_enabled: bool = false
var test_rate_target_pitch: float = 0.0
var test_rate_target_roll: float = 0.0

## Bumpless handover: frames and step used to walk the published cyclic to its
## new value right after a mode change: the published cyclic is blended from the
## pre-switch value into the new command over HANDOVER_FRAMES at 60 Hz, then the
## blend weight hits zero exactly.
const HANDOVER_FRAMES := 12
const HANDOVER_STEP := 1.0 / HANDOVER_FRAMES
var _handover_weight: float = 0.0
var _handover_pitch: float = 0.0
var _handover_roll: float = 0.0
var _prev_policy: int = -1

# --- Final control outputs (mirrored for the HUD / external readers) ----------
var _final_pitch: float = 0.0
var _final_roll: float = 0.0
var _final_col: float = 0.0
## 总距手柄位置（0-1）。DIRECT 模式下它就是输出总距。
var collective_lever: float = 0.55
var _lever_initialised: bool = false
var _vertical_toggle_was_down: bool = false
var _dbg_vertical_mode: String = ""
var _dbg_precision: float = 1.0
var final_tail_collective: float = 0.0

## Compatibility mirrors: older debug readers use these names.
var _smoothed_pitch: float = 0.0
var _smoothed_roll: float = 0.0
var _smoothed_yaw: float = 0.0
var _alt_mode: int = 0
var auto_tail_base: float = 0.0
var _auto_target_pitch: float = 0.0
var _auto_target_roll: float = 0.0

# --- Debug Info ---------------------------------------------------------------
var _dbg_target_alt: float = 0.0
var _dbg_alt_status: String = ""
var _dbg_hover_status: String = ""
var _dbg_tt_roll_ff: float = 0.0
var _dbg_impact_threat: float = 0.0
var _dbg_radar_alt: float = -1.0
var _dbg_radar_start: Vector3 = Vector3.ZERO
var _dbg_radar_end: Vector3 = Vector3.ZERO
var _dbg_radar_hit: bool = false
var _dbg_mode: String = "MANUAL"
var _dbg_policy: String = "AUTO"
var _dbg_target_pitch: float = 0.0
var _dbg_target_roll: float = 0.0
var _dbg_err_pitch: float = 0.0
var _dbg_err_roll: float = 0.0
## Which guidance branch produced this frame's target (HUD/CSV trace).
var _dbg_guidance: String = ""
var _dbg_scheme: String = "KEYBOARD"
var _dbg_mouse_pitch: float = 0.0
var _dbg_mouse_heading: float = 0.0
var _dbg_mouse_bank: float = 0.0
var _dbg_mouse_yaw_rate: float = 0.0
var _dbg_flare: bool = false
var _dbg_flare_blend: float = 0.0
var _dbg_velocity_authority: float = 0.0
var _dbg_rate_cmd_pitch: float = 0.0
## Rate-mode pitch command after the one-sided limit shaping (rad/s).
## 0 on the attitude path. Proves whether the hand's reverse flick reached the FCS.
var _dbg_pitch_limit_cmd: float = 0.0
var _dbg_rate_cmd_roll: float = 0.0
var _dbg_act_rate_pitch: float = 0.0
var _dbg_act_rate_roll: float = 0.0
var _dbg_p_term_pitch: float = 0.0
var _dbg_p_term_roll: float = 0.0
var _dbg_d_term_pitch: float = 0.0
var _dbg_d_term_roll: float = 0.0
var _dbg_i_term_pitch: float = 0.0
var _dbg_i_term_roll: float = 0.0
var _dbg_ff_term_pitch: float = 0.0
var _dbg_ff_term_roll: float = 0.0
var _dbg_total_pitch: float = 0.0
var _dbg_total_roll: float = 0.0
var _dbg_sat_pitch: bool = false
var _dbg_sat_roll: bool = false
var _dbg_raw_rate_target_pitch: float = 0.0
var _dbg_raw_rate_target_roll: float = 0.0
var _dbg_filt_rate_pitch: float = 0.0
var _dbg_filt_rate_roll: float = 0.0
var _dbg_demand_pitch: float = 0.0
var _dbg_demand_roll: float = 0.0
var _dbg_tilt_cmd_pitch: float = 0.0
var _dbg_tilt_cmd_roll: float = 0.0
var _dbg_axis_authority: float = 0.0
var _dbg_rotor_cmd_tilt_pitch: float = 0.0
var _dbg_rotor_cmd_tilt_roll: float = 0.0
var _dbg_rotor_tilt_pitch: float = 0.0
var _dbg_rotor_tilt_roll: float = 0.0


func _ready() -> void:
	modes.policy = assist_policy


## Cycles the pilot-selectable mode policy (bound to a key by the controller).
func cycle_assist_policy() -> String:
	assist_policy = modes.cycle_policy()
	return modes.policy_name()


## 鼠标目标俯仰的真实闸门（弧度，未乘精度档）。
## 鼠标模块必须用同一个数钳位它的目标角，否则会攒下一段"幻影目标位移"：
## 到限位后往回推要先还完这段债，表现就是"反向输入没反应"。
func mouse_pitch_gate_rad() -> float:
	return deg_to_rad(minf(max_thrust_tilt_deg, mouse_pitch_rate_limit_deg))


func process_inputs(
	raw_col: float, raw_pitch: float, raw_roll: float, raw_yaw: float,
	main_torque: float, state: VehicleMotionState, ext: MH6ControlExtension, dt: float,
	scheme: int = 0, mouse_target_pitch: float = 0.0,
	mouse_target_heading: float = 0.0, mouse_target_bank: float = 0.0,
	mouse_yaw_rate: float = 0.0, mouse_pitch_rate: float = 0.0,
	mouse_precision: float = 1.0
) -> void:

	var mouse_scheme: bool = scheme == MMTHeliInputState.Scheme.MOUSE
	_dbg_scheme = "MOUSE" if mouse_scheme else "KEYBOARD"
	_dbg_precision = clampf(mouse_precision, 0.0, 1.0)
	_dbg_mouse_pitch = mouse_target_pitch
	_dbg_mouse_heading = wrapf(mouse_target_heading, -PI, PI)
	_dbg_mouse_bank = mouse_target_bank
	_dbg_mouse_yaw_rate = mouse_yaw_rate

	pilot_input.update(raw_pitch, raw_roll, raw_yaw, input_agility, pedal_smooth_speed, dt)
	_smoothed_pitch = pilot_input.pitch
	_smoothed_roll = pilot_input.roll
	_smoothed_yaw = pilot_input.yaw

	if enable_mode_toggle_key and InputMap.has_action(action_toggle_assist) and Input.is_action_just_pressed(action_toggle_assist):
		cycle_assist_policy()

	if state == null or ext == null:
		return

	# --- 1. Snapshot the airframe -------------------------------------------
	# Phase 2C-01: the snapshot is handed in by the body owner (generic motion
	# state + airframe extension). The filter no longer reads RigidBody3D.
	var f := _frame
	f.dt = dt
	f.state = state
	f.ext = ext
	f.basis = ext.body_basis
	f.local_vel = f.basis.inverse() * state.linear_velocity
	f.local_ang_vel = f.basis.inverse() * state.angular_velocity
	f.pitch_rad = asin(clampf(-f.basis.z.y, -1.0, 1.0))
	f.roll_rad = asin(clampf(f.basis.x.y, -1.0, 1.0))
	f.current_alt = state.position.y
	f.current_vy = state.vertical_velocity
	f.speed_mag = Vector2(f.local_vel.x, f.local_vel.z).length()
	f.raw_col = raw_col
	f.raw_pitch = raw_pitch
	f.raw_roll = raw_roll
	f.raw_yaw = raw_yaw
	f.main_torque = main_torque
	f.is_neutral_stick = pilot_input.is_neutral()

	# --- 2. Radar -------------------------------------------------------------
	altitude.sense_ground(f, self)

	# --- 3. Mode selection ----------------------------------------------------
	modes.policy = assist_policy
	modes.update(f.is_neutral_stick, f.speed_mag, hover_engage_speed, f.pitch_rad, f.roll_rad)
	if mouse_scheme:
		# Mouse Flight V1 rides the SAS attitude path: the velocity loop and the
		# AUTO policy sub-modes are out of scope for this scheme, so no autopilot
		# fights the mouse's target behaviour.
		modes.mode = MMTCFSModeManager.Mode.SAS

	# --- 3b. Flare arbitration ------------------------------------------------
	# The approach flare used to be evaluated before the mode and OR-ed into the
	# velocity loop, so selecting SAS / CRUISE / MANUAL still let the flare brake
	# the aircraft - every mode then *looked* like HOVER ASSIST. Flare is now an
	# explicit authority that only the AUTO policy grants: an assisted mode the
	# pilot selected by hand keeps doing exactly what it says.
	f.is_flaring = false
	f.flare_blend = 0.0
	var flare_authorised: bool = auto_flare_enabled \
		and modes.policy == MMTCFSModeManager.Policy.AUTO
	if flare_authorised and f.is_neutral_stick and f.radar_alt < flare_safety_alt:
		if f.speed_mag > 3.0:
			f.is_flaring = true
			f.flare_blend = clampf((f.speed_mag - 3.0) / 8.0, 0.0, 1.0)

	# --- 4. Altitude / collective --------------------------------------------
	# DIRECT_COLLECTIVE: the lever *is* the collective. Nothing else may touch it,
	# which is what stops ALT_HOLD from quietly adding power every time the pilot
	# tilts the disc and loses height.
	# Runtime toggle: V flips between the lever and the altitude hold in the mouse
	# scheme so both vertical strategies can be compared in the same flight.
	var toggle_pressed: bool = Input.is_physical_key_pressed(mouse_vertical_toggle_key)
	if toggle_pressed and not _vertical_toggle_was_down and mouse_scheme:
		mouse_uses_direct_collective = not mouse_uses_direct_collective
		print("[vertical] %s" % ("DIRECT" if mouse_uses_direct_collective else "ALT HOLD"))
	_vertical_toggle_was_down = toggle_pressed

	var direct_collective: bool = vertical_mode == 0
	if mouse_scheme and mouse_uses_direct_collective:
		direct_collective = true
	if direct_collective:
		if not _lever_initialised:
			collective_lever = _final_col if _final_col > 0.0 else hover_collective_trim
			_lever_initialised = true
		var lever_rate: float = collective_precision_adjust_rate if mouse_precision < 0.999 else collective_adjust_rate
		# Soft trim notch: inside +-deadband of the hover reference the lever moves
		# slower, which is what makes parking on hover easy in tight terrain. The
		# output is never locked, so the physics stays untouched.
		if collective_trim_deadband > 0.0 and absf(collective_lever - hover_collective_trim) <= collective_trim_deadband:
			lever_rate *= collective_deadband_rate_scale
		collective_lever = clampf(collective_lever + raw_col * lever_rate * f.dt, collective_min, collective_max)
		_final_col = collective_lever
		_dbg_alt_status = "DIRECT COLLECTIVE"
		_dbg_vertical_mode = "DIRECT"
	else:
		altitude.compute(f, self)
		_final_col = altitude.collective
		collective_lever = _final_col
		# Learn the real hover collective while genuinely holding altitude: this
		# is what makes the trim a reference instead of a guess.
		if auto_learn_trim and f.radar_alt > 2.0 and absf(f.current_vy) < 0.35 and f.local_vel.length() < 1.0:
			hover_collective_trim = lerpf(hover_collective_trim, _final_col, clampf(f.dt * 0.3, 0.0, 1.0))
		_dbg_vertical_mode = "ALT HOLD"

	# --- 5. Tail rotor --------------------------------------------------------
	# Mouse flight flies yaw as a rate: the hand's velocity is the command, so the
	# nose moves with the mouse and stops with it. Chasing an accumulated heading
	# target made a fast left flick keep turning right until the old goal was met.
	var yaw_rate_override: float = NAN
	if mouse_scheme:
		yaw_rate_override = clampf(mouse_yaw_rate, -deg_to_rad(mouse_yaw_rate_limit_dps),
			deg_to_rad(mouse_yaw_rate_limit_dps))
	else:
		heading.reset()
	tail.compute(pilot_input.yaw, f, self, yaw_rate_override)

	# --- 6. Horizontal guidance: pick the attitude target for this mode ------
	var target_pitch: float = 0.0
	var target_roll: float = 0.0
	var automatic: bool = false
	var manual_direct: bool = modes.is_manual_policy()

	# Bumpless transfer (Phase 2): a mode / authority change must not carry stale
	# controller state. The inner loop re-seeds its rate filters with the live
	# body rate and drops any integrator, the outer loop captures the attitude the
	# aircraft actually has, and the allocator starts from a clean demand.
	# A policy change counts too: going AUTO -> MANUAL while the stick is held
	# keeps the same Mode (MANUAL) but swaps the demand source, which would
	# otherwise step the cyclic.
	var policy_changed: bool = modes.policy != _prev_policy
	_prev_policy = modes.policy
	if modes.entered_mode or policy_changed:
		rate.reset(f.local_ang_vel.x, f.local_ang_vel.z)
		attitude.sync_to(f.pitch_rad, f.roll_rad)
		allocator.reset()
		axis_demand.clear()
		# The two branches to either side of the switch may legitimately ask for
		# very different cyclic (direct stick vs automatic demand). Slew the
		# published cyclic so the airframe is not kicked, while normal control in
		# steady state stays direct and unlimited.
		_handover_weight = 1.0

	if manual_direct:
		# MANUAL policy = direct control. The shaped stick *is* the cyclic
		# command: there is no attitude target and no rate PID, so releasing
		# the stick leaves the airframe turning on its own aerodynamic damping
		# instead of levelling itself.
		velocity.reset_integrator()
		_dbg_hover_status = "MANUAL DIRECT"
		_dbg_guidance = "DIRECT CYCLIC"
		rate.compute_manual(pilot_input.pitch, pilot_input.roll, f, self)
	elif mouse_scheme:
		# Mouse Flight V1: the pilot aims a target attitude, the cascade flies
		# to it. The velocity loop is deliberately not engaged (V1 scope), so a
		# mouse-driven aircraft never "cleans up" speed behind the pilot's back.
		velocity.reset_integrator()
		# Assist off in the mouse scheme: no target slew and no automatic error
		# clamp. The mouse target *is* the attitude the pilot asked for, and the
		# cascade may reach it at full rate; only the geometric limits below apply.
		automatic = false
		# The gate is the thrust direction, not the body attitude: tilt of the
		# disc is what turns rotor thrust into horizontal acceleration.
		# Precision also shrinks the thrust tilt gate, so the dial controls both
		# how fast the hand moves and how far the thrust vector may point.
		var tilt_limit: float = deg_to_rad(max_thrust_tilt_deg) * clampf(mouse_precision, 0.05, 1.0)
		target_pitch = clampf(mouse_target_pitch, -tilt_limit, tilt_limit)
		target_roll = clampf(mouse_target_bank, -tilt_limit, tilt_limit)
		var tilt_mag: float = sqrt(target_pitch * target_pitch + target_roll * target_roll)
		if tilt_mag > tilt_limit and tilt_mag > 0.0001:
			var tilt_scale: float = tilt_limit / tilt_mag
			target_pitch *= tilt_scale
			target_roll *= tilt_scale
		_dbg_hover_status = "MOUSE TARGET"
		_dbg_guidance = "MOUSE ATTITUDE"
		attitude.compute(target_pitch, target_roll, f, self, automatic)
		if test_rate_hook_enabled:
			rate.compute(test_rate_target_pitch, test_rate_target_roll, f, self)
		elif mouse_pitch_rate_mode:
			# Pitch is a rate command in this mode: the nose turns only while the
			# hand is moving, so a reversed flick reverses immediately. Roll keeps
			# using the attitude outer loop (A/D is a hold-to-bank axis).
			var pitch_cmd: float = mouse_pitch_rate
			# Rate control has no angle of its own: hold the *thrust tilt* limit
			# with a soft spring, otherwise inertia carries the nose past it.
			var p_limit: float = deg_to_rad(minf(max_thrust_tilt_deg, mouse_pitch_rate_limit_deg)) * clampf(mouse_precision, 0.05, 1.0)
			# One-sided gate: only the command that pushes FURTHER OUT is blocked,
			# the returning direction always passes. Zeroing both directions at the
			# boundary is what makes "reverse the mouse after the limit" do nothing.
			var outward: float = pitch_cmd * signf(f.pitch_rad) if f.pitch_rad != 0.0 else 0.0
			# Approaching the gate, fade the OUTWARD command out proportionally: the
			# nose arrives at the limit already decelerating instead of slamming into
			# it and coasting past on inertia (which is what made the nose hunt
			# around the limit). The returning direction is never scaled — that is
			# the whole point of a one-sided limit.
			if outward > 0.0:
				var taper_rad: float = deg_to_rad(maxf(mouse_pitch_limit_taper_deg, 0.001))
				var room_rad: float = maxf(p_limit - absf(f.pitch_rad), 0.0)
				pitch_cmd *= clampf(room_rad / taper_rad, 0.0, 1.0)
			# Beyond the limit (inertia, trim drift) the spring still pulls back in.
			if absf(f.pitch_rad) > p_limit:
				var overshoot: float = f.pitch_rad - clampf(f.pitch_rad, -p_limit, p_limit)
				pitch_cmd = clampf(pitch_cmd - overshoot * 4.0, -1.0, 1.0)
			var shaped_pitch_cmd: float = clampf(pitch_cmd, -PI * 0.5, PI * 0.5)
			_dbg_pitch_limit_cmd = shaped_pitch_cmd
			rate.compute(shaped_pitch_cmd, attitude.rate_target_roll, f, self)
		else:
			_dbg_pitch_limit_cmd = 0.0
			rate.compute(attitude.rate_target_pitch, attitude.rate_target_roll, f, self)

	else:
		var wants_velocity_loop: bool = enable_auto_hover and f.is_neutral_stick and (
			modes.mode == MMTCFSModeManager.Mode.HOVER_ASSIST
			or modes.mode == MMTCFSModeManager.Mode.CRUISE
		)
		if f.is_flaring or wants_velocity_loop:
			velocity.compute(f, self, modes.mode, modes.cruise_pitch)
			target_pitch = velocity.target_pitch
			target_roll = velocity.target_roll
			_dbg_hover_status = velocity.status
			_dbg_guidance = velocity.status
			automatic = true
		else:
			velocity.reset_integrator()
			automatic = false
			if f.is_neutral_stick and modes.mode == MMTCFSModeManager.Mode.SAS:
				# SAS: hold the attitude captured on release. No self-levelling.
				target_pitch = modes.hold_pitch
				target_roll = modes.hold_roll
				_dbg_hover_status = "SAS ATTITUDE HOLD"
				_dbg_guidance = "ATTITUDE HOLD"
			else:
				target_pitch = -pilot_input.pitch * deg_to_rad(max_pitch_deg)
				target_roll = -pilot_input.roll * deg_to_rad(max_roll_deg)
				_dbg_hover_status = "MANUAL CYCLIC"
				_dbg_guidance = "STICK ATTITUDE"

		# --- 7a. Attitude outer loop: angle error -> rate target --------------
		attitude.compute(target_pitch, target_roll, f, self, automatic)
		# --- 7b. Rate inner loop: rate error -> normalized axis demand --------
		if test_rate_hook_enabled:
			rate.compute(test_rate_target_pitch, test_rate_target_roll, f, self)
		else:
			rate.compute(attitude.rate_target_pitch, attitude.rate_target_roll, f, self)

	# --- 7c. Allocator: normalized axis demand -> MH-6 cyclic pitch/roll ------
	axis_demand.set_axes(rate.demand_pitch, rate.demand_roll)
	axis_demand.set_saturation(rate.pitch_saturated, rate.roll_saturated)
	allocator.apply(axis_demand, self)

	# --- 8. Publish ------------------------------------------------------------
	final_tail_collective = tail.collective
	_final_pitch = allocator.cyclic_pitch
	_final_roll = allocator.cyclic_roll

	# Bumpless handover: right after a switch the published cyclic is blended
	# from the value it had a frame earlier into the new command, and the blend
	# weight reaches exactly zero, so the handover always lands on the new
	# command instead of snapping when a frame counter expires.
	if _handover_weight > 0.0:
		_final_pitch = lerpf(_final_pitch, _handover_pitch, _handover_weight)
		_final_roll = lerpf(_final_roll, _handover_roll, _handover_weight)
		_handover_weight = maxf(0.0, _handover_weight - HANDOVER_STEP)
	_handover_pitch = _final_pitch
	_handover_roll = _final_roll

	# --- 8b. Publish the Phase 2C-02 control demand ---------------------------
	# The FCS ends here: it states WHAT it wants in normalized control space and
	# never which actuator does it. The body owner allocates this demand onto the
	# actuators (Phase 2C-03/2C-04) and applies it.
	demand.clear()
	demand.tick = state.tick
	demand.source = &"mh6.fcs"
	demand.set_channel(VehicleControlDemand.CH_VERTICAL, _final_col)
	demand.set_channel(VehicleControlDemand.CH_PITCH, _final_pitch)
	demand.set_channel(VehicleControlDemand.CH_ROLL, _final_roll)
	demand.set_channel(VehicleControlDemand.CH_YAW, final_tail_collective)

	_dbg_target_alt = altitude.target_alt
	_dbg_alt_status = altitude.status
	_dbg_impact_threat = altitude.impact_threat
	_dbg_radar_alt = f.radar_alt
	_dbg_radar_start = f.radar_start
	_dbg_radar_end = f.radar_end
	_dbg_radar_hit = f.radar_hit
	_dbg_tt_roll_ff = velocity.tt_roll_ff
	_alt_mode = altitude.mode
	auto_tail_base = tail.auto_base
	_auto_target_pitch = target_pitch
	_auto_target_roll = target_roll
	_dbg_mode = modes.mode_name()
	_dbg_policy = modes.policy_name()
	_dbg_flare = f.is_flaring
	_dbg_flare_blend = f.flare_blend
	_dbg_velocity_authority = velocity.authority
	# In MANUAL the attitude loop never ran: report the live attitude as the
	# "target" so the HUD does not show a stale number from the previous mode.
	if manual_direct:
		_dbg_target_pitch = f.pitch_rad
		_dbg_target_roll = f.roll_rad
		_dbg_err_pitch = 0.0
		_dbg_err_roll = 0.0
	else:
		_dbg_target_pitch = attitude.target_pitch
		_dbg_target_roll = attitude.target_roll
		_dbg_err_pitch = attitude.err_pitch
		_dbg_err_roll = attitude.err_roll
	# --- Rate stage trace (Phase 2 cascaded loop) -----------------------------
	_dbg_rate_cmd_pitch = rate.rate_cmd_pitch
	_dbg_rate_cmd_roll = rate.rate_cmd_roll
	_dbg_raw_rate_target_pitch = attitude.raw_rate_target_pitch
	_dbg_raw_rate_target_roll = attitude.raw_rate_target_roll
	_dbg_act_rate_pitch = f.local_ang_vel.x
	_dbg_act_rate_roll = f.local_ang_vel.z
	_dbg_filt_rate_pitch = rate.filtered_rate_pitch
	_dbg_filt_rate_roll = rate.filtered_rate_roll
	_dbg_p_term_pitch = rate.p_term_pitch
	_dbg_p_term_roll = rate.p_term_roll
	_dbg_i_term_pitch = rate.i_term_pitch
	_dbg_i_term_roll = rate.i_term_roll
	_dbg_d_term_pitch = rate.d_term_pitch
	_dbg_d_term_roll = rate.d_term_roll
	_dbg_ff_term_pitch = rate.ff_term_pitch
	_dbg_ff_term_roll = rate.ff_term_roll
	_dbg_total_pitch = rate.total_pitch
	_dbg_total_roll = rate.total_roll
	_dbg_sat_pitch = rate.pitch_saturated
	_dbg_sat_roll = rate.roll_saturated
	_dbg_demand_pitch = rate.demand_pitch
	_dbg_demand_roll = rate.demand_roll
	_dbg_axis_authority = allocator.authority
	# --- Rotor / swashplate lag: command vs actual disc tilt ------------------
	# Phase 2C-01: rotor feedback arrives in the airframe extension, captured once
	# per frame by the body owner. The filter must not resolve nodes any more.
	if ext.valid:
		_dbg_rotor_cmd_tilt_pitch = ext.hud_cyclic_pitch * 0.20
		_dbg_rotor_cmd_tilt_roll = ext.hud_cyclic_roll * 0.18
		_dbg_rotor_tilt_pitch = ext.hud_tilt_x
		_dbg_rotor_tilt_roll = ext.hud_tilt_z
	else:
		_dbg_rotor_cmd_tilt_pitch = 0.0
		_dbg_rotor_cmd_tilt_roll = 0.0
		_dbg_rotor_tilt_pitch = 0.0
		_dbg_rotor_tilt_roll = 0.0


func apply_to_rotors(main_rotor: MMTRotorComponent, tail_rotor: MMTRotorComponent) -> void:
	if main_rotor:
		main_rotor.current_collective = _final_col
		main_rotor.current_cyclic_pitch = _final_pitch
		main_rotor.current_cyclic_roll = _final_roll
	if tail_rotor:
		tail_rotor.current_collective = final_tail_collective


func get_debug_info() -> Dictionary:
	return {
		"dbg_target_alt": _dbg_target_alt,
		"dbg_alt_status": _dbg_alt_status,
		"dbg_hover_status": _dbg_hover_status,
		"dbg_tt_roll_ff": _dbg_tt_roll_ff,
		"dbg_radar_alt": _dbg_radar_alt,
		"dbg_impact_threat": _dbg_impact_threat,
		"dbg_radar_start": _dbg_radar_start,
		"dbg_radar_end": _dbg_radar_end,
		"dbg_radar_hit": _dbg_radar_hit,
		# Phase 1 additions: target -> actual attitude -> rate -> cyclic chain.
		"dbg_mode": _dbg_mode,
		"dbg_policy": _dbg_policy,
		"dbg_target_pitch": _dbg_target_pitch,
		"dbg_target_roll": _dbg_target_roll,
		"dbg_err_pitch": _dbg_err_pitch,
		"dbg_err_roll": _dbg_err_roll,
		"dbg_cyclic_pitch": _final_pitch,
		"dbg_cyclic_roll": _final_roll,
		# V2.1 diagnostics: the whole cascade is now observable.
		"dbg_guidance": _dbg_guidance,
		"dbg_scheme": _dbg_scheme,
		# Collective lever / vertical authority (Direct Collective mode).
		"dbg_lever": collective_lever,
		"dbg_trim": hover_collective_trim,
		"dbg_vertical_mode": _dbg_vertical_mode,
		"dbg_precision": _dbg_precision,
		"dbg_mouse_pitch": _dbg_mouse_pitch,
		"dbg_mouse_heading": _dbg_mouse_heading,
		"dbg_mouse_bank": _dbg_mouse_bank,
		"dbg_mouse_yaw_rate": _dbg_mouse_yaw_rate,
		"dbg_flare": _dbg_flare,
		"dbg_flare_blend": _dbg_flare_blend,
		"dbg_velocity_authority": _dbg_velocity_authority,
		"dbg_rate_cmd_pitch": _dbg_rate_cmd_pitch,
		"dbg_pitch_limit_cmd": _dbg_pitch_limit_cmd,
		"dbg_rate_cmd_roll": _dbg_rate_cmd_roll,
		"dbg_act_rate_pitch": _dbg_act_rate_pitch,
		"dbg_act_rate_roll": _dbg_act_rate_roll,
		"dbg_p_term_pitch": _dbg_p_term_pitch,
		"dbg_p_term_roll": _dbg_p_term_roll,
		"dbg_d_term_pitch": _dbg_d_term_pitch,
		"dbg_d_term_roll": _dbg_d_term_roll,
		# Phase 2 cascade: full inner-loop observability.
		"dbg_i_term_pitch": _dbg_i_term_pitch,
		"dbg_i_term_roll": _dbg_i_term_roll,
		"dbg_ff_term_pitch": _dbg_ff_term_pitch,
		"dbg_ff_term_roll": _dbg_ff_term_roll,
		"dbg_total_pitch": _dbg_total_pitch,
		"dbg_total_roll": _dbg_total_roll,
		"dbg_sat_pitch": _dbg_sat_pitch,
		"dbg_sat_roll": _dbg_sat_roll,
		"dbg_raw_rate_target_pitch": _dbg_raw_rate_target_pitch,
		"dbg_raw_rate_target_roll": _dbg_raw_rate_target_roll,
		"dbg_filt_rate_pitch": _dbg_filt_rate_pitch,
		"dbg_filt_rate_roll": _dbg_filt_rate_roll,
		"dbg_demand_pitch": _dbg_demand_pitch,
		"dbg_demand_roll": _dbg_demand_roll,
		"dbg_axis_authority": _dbg_axis_authority,
		"dbg_rotor_cmd_tilt_pitch": _dbg_rotor_cmd_tilt_pitch,
		"dbg_rotor_cmd_tilt_roll": _dbg_rotor_cmd_tilt_roll,
		"dbg_rotor_tilt_pitch": _dbg_rotor_tilt_pitch,
		"dbg_rotor_tilt_roll": _dbg_rotor_tilt_roll,
	}

























