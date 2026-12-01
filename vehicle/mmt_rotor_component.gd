# res://vehicle/mmt_rotor_component.gd
extends MMTForceComponentTEMP
class_name MMTRotorComponent

enum RotorType { MAIN, TAIL }

## 转子转动惯量（千克·平方米）。
@export_category("Rotor Specs")
## MAIN 主旋翼沿盘面法线出力，TAIL 尾桨沿机体右向出力。
@export var rotor_type: RotorType = RotorType.MAIN
## 桨盘半径（米），主旋翼 4.1 即直径 8.2 米。
@export var rotor_radius: float = 4.1
## 转子转动惯量（千克·平方米）。
@export var rotor_inertia: float = 40.0
## 旋翼旋转方向，1 或 -1。
@export var spin_direction: float = 1.0

@export_category("Actuator Wiring (KA-58 L2)")
## 执行器消费者 ID。留空 = 按 `rotor_type` 取 MH-6 默认值（main_rotor / tail_rotor），
## 因此 MH-6 场景无需任何改动。共轴双旋翼的两副主旋翼必须显式填不同值，
## 否则 ActuatorCommandFrame 会把第二个消费者判成重复。
@export var consumer_id: StringName = &""
## 读取的执行器通道。留空 = 按 `rotor_type` 取 MH-6 默认通道。
@export var collective_channel: StringName = &""
@export var cyclic_pitch_channel: StringName = &""
@export var cyclic_roll_channel: StringName = &""
## 力贡献的 source id。留空 = MH-6 默认（mh6.main_rotor.lift / mh6.tail_rotor.lift）。
## 共轴双旋翼各填一个，才能在累加器/影子日志里分别审计两副旋翼。
@export var lift_source_id: StringName = &""
@export var reaction_source_id: StringName = &""

## 周期变距命令到实际盘倾的一阶滞后速率（1/秒）。
@export_category("Aerodynamics")
## 总距到推力的比例，越大同样总距出力越大。
@export var lift_coefficient: float = 1.38
## 周期变距命令到实际盘倾的一阶滞后速率（1/秒）。
@export var cyclic_lag_rate: float = 12.0

## 参考悬停转速（RPM）。
@export var reference_hover_rpm: float = 450.0
## 最大升力（牛）。
@export var max_lift_force: float = 28000.0

## 型阻扭矩（牛·米）。
@export var profile_drag_torque: float = 300.0
## 诱导阻力扭矩（牛·米）。
@export var induced_drag_torque: float = 1800.0

@export_category("Rotor Thrust Response (Phase 3)")
## Effect A switch. OFF restores the Phase 2 behaviour exactly (thrust is
## instantaneous with collective, only the swashplate lag remains).
## This is a lumped thrust-response lag, NOT a rotor-inflow model - see
## 集总推力响应滞后开关，关闭 = Phase 2 行为。
@export var inflow_enabled: bool = false
## First-order time constant of the thrust build-up / decay (s). This is NOT the
## swashplate lag: `cyclic_lag_rate` delays the thrust direction, this delays the
## thrust magnitude. Keep them conceptually separate - do not tune one to fix
## 推力建立/衰减的一阶时间常数（秒）。
@export_range(0.05, 0.60, 0.01) var inflow_time_constant_s: float = 0.18

@export_category("Rotor Translational Lift (Phase 3)")
## Effect B switch. Gives the main rotor extra thrust as it moves through the air
## (ETL). OFF restores the Phase 2 behaviour exactly. Main rotor only: the tail
## 平移升力（ETL）开关，仅主旋翼。
@export var translational_lift_enabled: bool = false
## ETL 达到满增益的参考空速（米/秒）。
@export_range(2.0, 40.0, 0.5) var etl_reference_speed_mps: float = 12.0
## ETL 最大增益（0.15 = +15%）。
@export_range(0.0, 0.50, 0.01) var etl_max_gain: float = 0.15
## ETL 一阶滤波时间常数（秒）。
@export_range(0.05, 2.0, 0.05) var etl_filter_tau_s: float = 0.35

## 轴向气流到诱导损失的增益。
@export_range(0.0, 40.0, 0.5) var induced_loss_gain: float = 12.0
## 诱导损失占基础升力的最大比例。
@export_range(0.0, 0.95, 0.05) var induced_loss_cap: float = 0.5

@export_category("Tail Rotor Efficiency (Phase 3)")
## Effect D switch. A tail rotor working in edgewise flow (side slip, crosswind)
## produces less thrust for the same collective. Tail rotor only. OFF restores
## 尾桨侧流效率损失开关。
@export var tail_efficiency_enabled: bool = false
## 尾桨效率损失达到满值的参考侧流速度（米/秒）。
@export_range(2.0, 40.0, 0.5) var tail_efficiency_reference_mps: float = 12.0
## 尾桨最大效率损失比例（0.10 = -10%）。
@export_range(0.0, 0.60, 0.01) var tail_efficiency_max_loss: float = 0.10



# --- Control inputs (written by InputFilter) ---------------------------------
var current_collective: float = 0.0
var current_cyclic_pitch: float = 0.0
var current_cyclic_roll: float = 0.0

# --- Internal physics state --------------------------------------------------
var rotor_rpm: float = 0.0
var spin_vel: float = 0.0           # Current angular velocity in rad/s (signed).
var drive_torque: float = 0.0
var drivetrain_inertia: float = 0.0 # Equivalent inertia from the connected drivetrain.

## 制动扭矩（Nm，输出轴）。由变速箱统一分配后写入，旋翼自己不决定大小。
var brake_torque: float = 0.0

## 诊断：驱动力矩（本轴端，Nm）。
var debug_drive_torque: float = 0.0
## 诊断：气动阻力矩（本轴端，Nm）。
var debug_aero_torque: float = 0.0
## 诊断：制动力矩（本轴端，Nm）。
var debug_brake_torque: float = 0.0
## 诊断：合扭矩（本轴端，Nm）。
var debug_net_torque: float = 0.0
## 诊断：旋翼自惯量与传动折算惯量（kg·m²）。
var debug_rotor_inertia: float = 0.0
var debug_drivetrain_inertia: float = 0.0
## 诊断：积分前后角速度（rad/s）。
var debug_omega_pre: float = 0.0
## 诊断：积分器与制动分配各自实际使用的惯量。
var debug_integrator_inertia_used: float = 0.0
var debug_brake_inertia_used: float = 0.0
var debug_inertia_mismatch: float = 0.0
var debug_omega_post: float = 0.0
## 诊断：本帧参与积分的总惯量（kg·m²）。
var debug_total_inertia: float = 0.0
## 制动分配与积分共用的有效惯量（本帧 push_drive_torque 写入）。
var effective_total_inertia: float = 0.0

## [Read-only] The magnitude of the aerodynamic drag torque generated in the current frame.
var aero_drag_torque_magnitude: float = 0.0
## [Read-only] The lift vector applied to the parent body in world coordinates for the current frame.
var lift_force_world: Vector3 = Vector3.ZERO

var _actual_tilt_x: float = 0.0
var _actual_tilt_z: float = 0.0

## Phase 3 effect A: lumped thrust-response state (see vehicle/dyn/mmt_rotor_response.gd).
var _inflow: MMTRotorResponse = MMTRotorResponse.new()
## Phase 3 effect B: translational lift gain (see vehicle/dyn/mmt_translational_lift.gd).
var _etl: MMTTranslationalLift = MMTTranslationalLift.new()
## Wind velocity at the hub, queried from the parent body once per step.
var _wind_at_hub: Vector3 = Vector3.ZERO
## Air-relative velocity component along the thrust axis (m/s, + = climbing).
var _dbg_axial_flow: float = 0.0
var _dbg_etl_inplane: float = 0.0
## Phase 3 effect D: efficiency multiplier applied to the tail rotor (1.0 = no loss).
var _tail_eff: float = 1.0

var _parent_body: RigidBody3D
var _local_transform_cache: Transform3D
var _cache_initialized: bool = false

func _ready() -> void:
	var p = get_parent()
	while p:
		if p is RigidBody3D:
			_parent_body = p
			break
		p = p.get_parent()
	_inflow.set_rotor_radius(rotor_radius)
	_inflow.time_constant_s = inflow_time_constant_s
	_inflow.enabled = inflow_enabled
	_inflow.reset(0.0)

func _ensure_cache_initialized(state: PhysicsDirectBodyState3D) -> void:
	if _cache_initialized:
		return
	# Cache the component's local transform relative to the RigidBody.
	# This remains constant after the first physics frame.
	_local_transform_cache = state.transform.affine_inverse() * global_transform
	_cache_initialized = true

# --- Drivetrain Interface ----------------------------------------------------

func get_feedback_rpm(_upstream_rpm: float, _dt: float) -> float:
	return rotor_rpm

func push_drive_torque(in_torque: float, in_inertia: float, _dt: float) -> void:
	drive_torque = in_torque
	drivetrain_inertia = in_inertia
	effective_total_inertia = rotor_inertia + drivetrain_inertia

# --- Phase 2B-02 shadow capture ----------------------------------------------
# Optional read-only sink. Null in normal play; only test harnesses assign it.
# It receives the ALREADY COMPUTED force / torque / world application point and
# must never be used to drive the rotor. See
# docs/vehicle_framework/MH6_FORCE_SHADOW_DATA_SCHEMA.md.
var force_shadow: MH6ForceShadowRecorder = null
# Phase 2B-03: the vehicle's force sink. When set, this rotor does NOT touch the
# rigid body - it only computes and submits F1/F2/F3 to the owner's accumulator.
# Null means LEGACY_REFERENCE: apply directly, exactly as before.
var force_sink: VehicleForceAccumulator = null
const SOURCE_MAIN_LIFT: StringName = &"mh6.main_rotor.lift"
const SOURCE_MAIN_REACTION: StringName = &"mh6.main_rotor.reaction_torque"
const SOURCE_TAIL_LIFT: StringName = &"mh6.tail_rotor.lift"
# Phase 2B-02.1 (D2/D3 evidence; only written while `force_shadow` is set):
# which physics frame produced the current `aero_drag_torque_magnitude`, the rpm
# that value was derived from, and the spin state the transmission projection
# left behind. Diagnostic stamps only — no formula reads them.
var drag_torque_tick: int = -1
var rpm_basis_for_drag: float = 0.0
var spin_vel_projected: float = NAN

# Phase 2C-05: actuator command intake. The body owner dispatches one validated
# ActuatorCommandFrame per physics frame; this rotor reads ITS channels from it
# instead of being written to through a direct property poke. The rotor keeps
# doing the physics (spin integration, lift, tilt, reaction torque) — only the
# command input path changed.
var last_applied_frame_id: int = -1
var last_applied_tick: int = -1
## Channels the frame did not command this frame (should stay empty in nominal
## flight; non-empty means the allocator rejected or skipped a channel).
var last_missing_channels: Array[StringName] = []


# --- Actuator wiring resolution (KA-58 L2) -----------------------------------
# Every override falls back to the pre-L2 MH-6 behaviour when left empty, so a
# scene that does not opt in is byte-identical to the pre-L2 build.

func resolved_consumer_id() -> StringName:
	if consumer_id != &"":
		return consumer_id
	return &"mh6.main_rotor" if rotor_type == RotorType.MAIN else &"mh6.tail_rotor"


func resolved_collective_channel() -> StringName:
	if collective_channel != &"":
		return collective_channel
	return (VehicleCapabilities.CH_TAIL_COLLECTIVE if rotor_type == RotorType.TAIL
			else VehicleCapabilities.CH_COLLECTIVE)


func resolved_cyclic_pitch_channel() -> StringName:
	if cyclic_pitch_channel != &"":
		return cyclic_pitch_channel
	return VehicleCapabilities.CH_CYCLIC_PITCH


func resolved_cyclic_roll_channel() -> StringName:
	if cyclic_roll_channel != &"":
		return cyclic_roll_channel
	return VehicleCapabilities.CH_CYCLIC_ROLL


func resolved_lift_source_id() -> StringName:
	if lift_source_id != &"":
		return lift_source_id
	return SOURCE_TAIL_LIFT if rotor_type == RotorType.TAIL else SOURCE_MAIN_LIFT


func resolved_reaction_source_id() -> StringName:
	if reaction_source_id != &"":
		return reaction_source_id
	return SOURCE_MAIN_REACTION


## Applies this rotor's channels from a dispatched frame.
## Returns false when the frame is unusable (wrong state, already consumed by
## this rotor, or stamped for another tick) — the caller must then treat the
## rotors as uncommanded rather than silently flying last frame's values.
func consume_actuator_frame(frame: ActuatorCommandFrame, current_tick: int) -> bool:
	if frame == null or frame.state != ActuatorCommandFrame.State.DISPATCHED:
		return false
	var consumer: StringName = resolved_consumer_id()
	if not frame.consume(consumer, current_tick):
		return false
	last_missing_channels.clear()
	var col_channel: StringName = resolved_collective_channel()
	if frame.is_available(col_channel):
		current_collective = frame.get_target(col_channel)
	else:
		last_missing_channels.append(col_channel)
	if rotor_type == RotorType.MAIN:
		var pitch_channel: StringName = resolved_cyclic_pitch_channel()
		if frame.is_available(pitch_channel):
			current_cyclic_pitch = frame.get_target(pitch_channel)
		else:
			last_missing_channels.append(pitch_channel)
		var roll_channel: StringName = resolved_cyclic_roll_channel()
		if frame.is_available(roll_channel):
			current_cyclic_roll = frame.get_target(roll_channel)
		else:
			last_missing_channels.append(roll_channel)
	last_applied_frame_id = frame.frame_id
	last_applied_tick = frame.physics_tick
	return true

# --- Core Physics ------------------------------------------------------------

func apply_custom_forces(state: PhysicsDirectBodyState3D, dt: float) -> void:
	if not _parent_body:
		return
	_ensure_cache_initialized(state)

	# 1. Get rotor hub position and body orientation.
	var global_xform: Transform3D = state.transform * _local_transform_cache
	var hub_pos: Vector3 = global_xform.origin
	
	# CRITICAL: Use the body's basis directly. This prevents issues from incorrect
	# node rotations in the editor and ensures forces are applied correctly.
	var body_basis: Basis = state.transform.basis
	var up_dir: Vector3 = body_basis.y
	var forward_dir: Vector3 = -body_basis.z
	var right_dir: Vector3 = body_basis.x

	# 2. Integrate rotor angular velocity.
	var omega = spin_vel
	var drag_rpm_ratio = rotor_rpm / max(reference_hover_rpm, 1.0)
	var dynamic_pressure_factor = drag_rpm_ratio * drag_rpm_ratio

	var active_drag_torque_nominal = profile_drag_torque + induced_drag_torque * abs(current_collective)
	aero_drag_torque_magnitude = active_drag_torque_nominal * dynamic_pressure_factor
	if force_shadow:
		# D2 evidence: `rotor_rpm` here still holds the PREVIOUS frame's value
		# (it is only rewritten below, after the integrator), so this stamp says
		# exactly which rpm produced the drag torque the FCS will consume next.
		rpm_basis_for_drag = rotor_rpm
		drag_torque_tick = Engine.get_physics_frames()
	var aero_drag_signed = -sign(omega) * aero_drag_torque_magnitude

	var net_torque = drive_torque * spin_direction + aero_drag_signed
	var total_inertia_override: float = 0.0
	# 制动扭矩由变速箱统一分配后写入；这里只把它当成与驱动同级的反向力矩，
	# 不去覆盖转动惯量——传动折算惯量仍留在模型里。
	var braking := brake_torque > 0.0 and absf(spin_vel) > 0.0001
	# 诊断：分离各路扭矩（全部是本旋翼轴端值）。
	debug_drive_torque = drive_torque * spin_direction
	debug_aero_torque = aero_drag_signed
	debug_brake_torque = -signf(spin_vel) * brake_torque if braking else 0.0
	debug_omega_pre = spin_vel
	debug_rotor_inertia = rotor_inertia
	debug_drivetrain_inertia = drivetrain_inertia
	if braking:
		net_torque += -signf(spin_vel) * brake_torque
	var total_inertia: float = effective_total_inertia if effective_total_inertia > 0.01 else rotor_inertia + drivetrain_inertia
	debug_net_torque = net_torque
	debug_total_inertia = total_inertia
	debug_integrator_inertia_used = total_inertia
	if total_inertia_override > 0.0:
		total_inertia = total_inertia_override


	if total_inertia > 0.01:
		spin_vel += (net_torque / total_inertia) * dt
		# A brake must not bounce through zero: stop where it crossed.
		if braking and spin_vel * omega <= 0.0:
			spin_vel = 0.0

	# Prevent perpetual slow spinning when there is no drive.
	if (drive_torque < 1.0 or braking) and abs(spin_vel) < 0.5:
		spin_vel = 0.0

	rotor_rpm = abs(spin_vel) * 9.5493 # rad/s to RPM conversion
	debug_omega_post = spin_vel

	# 3. Apply reaction torque to the body (main rotor only).
	if rotor_type == RotorType.MAIN:
		var reaction_sign := -spin_direction
		var reaction_torque: Vector3 = up_dir * (reaction_sign * aero_drag_torque_magnitude)
		# Phase 2B-02 shadow capture: exactly the vector about to be applied.
		if force_shadow:
			force_shadow.capture_torque(
				MH6ForceShadowTypes.Source.MAIN_ROTOR_REACTION,
				MH6ForceShadowTypes.Stage.ROTOR_STEP,
				reaction_torque,
				{
					"spin_direction": spin_direction,
					"drag_torque": aero_drag_torque_magnitude,
					"reaction_sign": reaction_sign,
					"up_dir": up_dir,
					"rpm_basis": rpm_basis_for_drag,
					"drag_torque_tick": float(drag_torque_tick),
					"capture_tick": float(Engine.get_physics_frames()),
					"spin_vel_before": omega,
					"spin_vel_after": spin_vel,
				})
		if force_sink != null:
			# Phase 2B-03: the owner applies this, not the rotor. Pure torque at the
			# COM, so it contributes no lever arm.
			force_sink.add_force(
				Vector3.ZERO, reaction_torque,
				VehicleForceAccumulator.com_world_of(state),
				resolved_reaction_source_id(), true)
		else:
			state.apply_torque(reaction_torque)

	# 4. Calculate cyclic pitch tilt with smoothing (main rotor only).
	if rotor_type == RotorType.MAIN:
		var target_tilt_x := current_cyclic_pitch * 0.20
		var target_tilt_z := current_cyclic_roll * 0.18
		_actual_tilt_x = lerpf(_actual_tilt_x, target_tilt_x, cyclic_lag_rate * dt)
		_actual_tilt_z = lerpf(_actual_tilt_z, target_tilt_z, cyclic_lag_rate * dt)

	# 5. Determine lift direction based on rotor type.
	var lift_dir: Vector3
	match rotor_type:
		RotorType.MAIN:
			# Lift is primarily upwards relative to the body, modified by cyclic tilt.
			lift_dir = (
				up_dir
				+ forward_dir * _actual_tilt_x
				+ right_dir * _actual_tilt_z
			).normalized()

		RotorType.TAIL:
			# CRITICAL for stability: Tail rotor force is applied purely along the body's
			# right-vector. This prevents it from inducing any pitching or rolling moments.
			lift_dir = right_dir * spin_direction

	# 6. Calculate final lift magnitude.
	var rpm_ratio = rotor_rpm / reference_hover_rpm
	var rpm_factor = rpm_ratio * rpm_ratio

	var base_lift: float = rpm_factor * current_collective * max_lift_force

	# Simulate lift loss from vertical airflow through the rotor (vortex ring state precursor).
	# Air-relative velocity: with the wind field enabled this is what the disc sees,
	# without wind it is exactly the ground velocity (Phase 2 behaviour).
	_wind_at_hub = Vector3.ZERO
	if _parent_body.has_method("get_wind_at"):
		_wind_at_hub = _parent_body.call("get_wind_at", hub_pos)
	var hub_vel: Vector3 = state.linear_velocity - _wind_at_hub
	var axial_flow: float = hub_vel.dot(lift_dir)
	_dbg_axial_flow = axial_flow
	var induced_loss = clampf(axial_flow * induced_loss_gain, 0.0, absf(base_lift) * induced_loss_cap)
	# Keep the loss aligned with the thrust direction, so a reversing rotor loses thrust
	# the same way a lifting one does.
	var final_lift: float = base_lift - signf(base_lift) * induced_loss
	# Phase 3 effect A: dynamic inflow efficiency (1.0 at equilibrium, <1.0 while the
	# induced velocity is still building or collapsing).
	if inflow_enabled:
		_inflow.enabled = true
		_inflow.time_constant_s = inflow_time_constant_s
		_inflow.set_rotor_radius(rotor_radius)
		final_lift *= _inflow.update(dt, final_lift, axial_flow)
	else:
		_inflow.enabled = false
		_inflow.efficiency = 1.0
	# Phase 3 effect B: translational lift. Uses the IN-PLANE part of the
	# air-relative velocity (the part that actually feeds the disc fresh air).
	# Hover -> in-plane speed 0 -> factor 1.0, so the Phase 2 trim does not move.
	if translational_lift_enabled and rotor_type == RotorType.MAIN:
		var inplane_vel: Vector3 = hub_vel - lift_dir * axial_flow
		_etl.enabled = true
		_etl.reference_speed_mps = etl_reference_speed_mps
		_etl.max_gain = etl_max_gain
		_etl.filter_tau_s = etl_filter_tau_s
		final_lift *= _etl.update(dt, inplane_vel.length())
		_dbg_etl_inplane = _etl.inplane_speed
	else:
		_etl.enabled = false
		_etl.factor = 1.0
		_dbg_etl_inplane = 0.0
	# Phase 3 effect D: edgewise-flow loss. Uses the IN-PLANE part of the air-relative
	# velocity across the tail disc (a rotor buried in crossflow works less
	# efficiently). Only applies to the tail rotor; the main rotor's equivalent is
	# already covered by effect B.
	if tail_efficiency_enabled and rotor_type == RotorType.TAIL:
		var tail_inplane: Vector3 = hub_vel - lift_dir * axial_flow
		var tx: float = clampf(tail_inplane.length() / maxf(tail_efficiency_reference_mps, 1.0), 0.0, 1.0)
		var tshape: float = tx * tx * (3.0 - 2.0 * tx)
		_tail_eff = 1.0 - tail_efficiency_max_loss * tshape
	else:
		_tail_eff = 1.0
	final_lift *= _tail_eff
	# The main rotor must never push the body downward, but the tail rotor MUST be able
	# to produce reverse thrust (negative collective) for authoritative right yaw.
	if rotor_type == RotorType.MAIN:
		final_lift = maxf(0.0, final_lift)

	lift_force_world = lift_dir * final_lift

	# 7. Apply the calculated force at the correct position.
	# Phase 2B-02: captured even when nothing is applied, so "zero force" stays
	# distinguishable from "source never asked".
	if force_shadow and absf(final_lift) <= 1.0:
		force_shadow.mark_skipped(
			MH6ForceShadowTypes.Source.TAIL_ROTOR_THRUST if rotor_type == RotorType.TAIL
					else MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST,
			MH6ForceShadowTypes.Stage.ROTOR_STEP,
			&"below_force_threshold")
	if absf(final_lift) > 1.0:
		var force_offset = hub_pos - state.transform.origin
		var application_world: Vector3 = hub_pos
		
		if rotor_type == RotorType.TAIL:
			var local_pos = _local_transform_cache.origin
			# To ensure the tail rotor only creates yaw torque, we virtually align its
			# force application point with the body's center of mass on the X and Y axes.
			# This leaves only the Z-axis lever arm, producing a pure yawing moment.
			local_pos.y = _parent_body.center_of_mass.y
			local_pos.x = _parent_body.center_of_mass.x
			
			# Convert the virtual local position back to a world-space offset.
			var virtual_hub_global = state.transform * local_pos
			force_offset = virtual_hub_global - state.transform.origin
			application_world = virtual_hub_global

		# Phase 2B-02 shadow capture: the world force and the world application
		# point (for the tail rotor this is the VIRTUAL hub, not the visual one).
		if force_shadow:
			force_shadow.capture_force(
				MH6ForceShadowTypes.Source.TAIL_ROTOR_THRUST if rotor_type == RotorType.TAIL
						else MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST,
				MH6ForceShadowTypes.Stage.ROTOR_STEP,
				lift_force_world,
				application_world,
				false,
				{
					"rpm": rotor_rpm,
					"reference_rpm": reference_hover_rpm,
					"collective": current_collective,
					"rpm_factor": rpm_factor,
					"base_lift": base_lift,
					"induced_loss": induced_loss,
					"inflow_eff": _inflow.efficiency,
					"etl_factor": _etl.factor,
					"spin_direction": spin_direction,
					"drag_torque": aero_drag_torque_magnitude,
					"tail_eff": _tail_eff,
					"lift_dir": lift_dir,
					"spin_vel_before": omega,
					"spin_vel_after": spin_vel,
					"spin_vel_post_projection": spin_vel_projected,
				})
		if force_sink != null:
			# Phase 2B-03: submit instead of applying. F1 keeps its real hub point
			# (its lever arm is what tilts the aircraft); F3 keeps the virtual hub.
			# KA-58 L2: the source id is per-rotor so a coaxial pair stays auditable.
			force_sink.add_force(lift_force_world, Vector3.ZERO, application_world,
					resolved_lift_source_id(), false)
		else:
			state.apply_force(lift_force_world, force_offset)

func get_debug_info() -> Dictionary:
	return {
		"type": "MAIN" if rotor_type == RotorType.MAIN else "TAIL",
		"rpm": rotor_rpm,
		"collective": current_collective,
		"drive_torque": drive_torque,
		"drag_torque": aero_drag_torque_magnitude,
		"lift_n": lift_force_world.length(),
		"spin_dir": spin_direction,
		# Commanded vs actual disc tilt (rad). The gap between the two is the
		# first-order actuator lag of the swashplate / blade flapping.
		"cyclic_pitch": current_cyclic_pitch,
		"cyclic_roll": current_cyclic_roll,
		"tilt_x": _actual_tilt_x,
		"tilt_z": _actual_tilt_z,
		# Phase 3 effect A - dynamic inflow state.
		"inflow_enabled": inflow_enabled,
		"inflow_vi": _inflow.v_i,
		"inflow_thrust_state": _inflow.thrust_state,
		"inflow_eff": _inflow.efficiency,
		"axial_flow": _dbg_axial_flow,
		"etl_enabled": translational_lift_enabled,
		"etl_factor": _etl.factor,
		"etl_inplane": _dbg_etl_inplane,
		"tail_eff_enabled": tail_efficiency_enabled,
		"tail_eff": _tail_eff,
		"wind_x": _wind_at_hub.x,
		"wind_z": _wind_at_hub.z,
	}













