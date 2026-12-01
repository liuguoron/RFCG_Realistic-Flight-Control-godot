# res://vehicle/mmt_heli_body.gd
extends RigidBody3D
class_name MMTHeliBody

## Phase 2B-03 — who owns F1-F4 on this airframe.
##
## LEGACY_REFERENCE: every component applies its own force straight into the
##   body (the pre-2B-03 code path). Default, because AC10 (bit-identical Golden
##   replay) is not met yet: the accumulator path changes float32 summation
##   order and diverges by 1e-6 on `cyc_p_cmd` in `pitch_dive_recovery`.
## ACCUMULATOR: components compute and submit ForceContributions, and
##   _integrate_forces() applies the summed force/torque exactly once through
##   VehicleForceAccumulator.apply_to(). Rotors never touch the body themselves.
##
## Promotion to ACCUMULATOR is a separate acceptance decision: set it per
## instance / per scene, or call set_force_application_mode() at runtime.
##
## The two modes are mutually exclusive by construction: the mode decides whether
## `force_sink` is set on the rotors, so a rotor either submits or applies.
enum ForceApplicationMode { LEGACY_REFERENCE = 0, ACCUMULATOR = 1 }

## Which F1-F4 application path is active. Ships as LEGACY_REFERENCE until the
## numeric-equivalence gate (task book §12, AC10) passes.
@export var force_application_mode: ForceApplicationMode = ForceApplicationMode.LEGACY_REFERENCE

## Per-instance, per-frame force sink. Created once, reused every frame.
var force_accumulator: VehicleForceAccumulator = VehicleForceAccumulator.new()

const SOURCE_FUSELAGE_DRAG: StringName = &"mh6.fuselage.drag"

## Phase 2C — which control path drives the rotors.
##
## LEGACY: the FCS writes rotor properties directly (pre-2C). Kept as the A/B
##   reference and the rollback path; it is the only path that calls
##   `apply_to_rotors()`.
## ALLOCATOR: the FCS publishes a VehicleControlDemand, the allocator maps it onto
##   an ActuatorCommandFrame, and each rotor consumes its own channels from that
##   validated frame. The FCS never touches a rotor node.
enum ControlPathMode { LEGACY = 0, ALLOCATOR = 1 }

## Active control path. See ControlPathMode.
@export var control_path_mode: ControlPathMode = ControlPathMode.ALLOCATOR

## Per-instance allocator (created once, reused every frame) and the two snapshots
## it consumes. The allocator is fed exactly once per physics frame.
var control_allocator: VehicleControlAllocator = VehicleControlAllocator.new()
var control_state: VehicleMotionState = VehicleMotionState.new()
var control_extension: MH6ControlExtension = MH6ControlExtension.new()
## Configuration diagnostics from _ready(); empty means the profile was accepted.
var control_config_errors: Array[Dictionary] = []
## Last allocate/dispatch failure, for tests and the HUD.
var control_path_error: String = ""
var control_frames_dispatched: int = 0

## Phase 2D: the assembly that validates this airframe's module composition.
## It binds nodes that already exist in the scene (2D-06 transitional binding);
## it does NOT create the rotors and it does NOT touch the physics paths.
var assembly: VehicleAssembly = null
var assembly_report: PackedStringArray = PackedStringArray()

## 把飞行员输入转换成旋翼指令的飞控。
@export_category("Components")
## 驱动传动系统的涡轴发动机。
@export var turboshaft   : MMTTurboshaftComponent
## 把扭矩分配给主旋翼与尾桨的变速箱。
@export var transmission : MMTHeliTransmissionComponent
## 主旋翼，桨毂位置同时也是升力作用点。
@export var main_rotor   : MMTRotorComponent
## 尾桨（反扭矩）。
@export var tail_rotor   : MMTRotorComponent
## 把飞行员输入转换成旋翼指令的飞控。
@export var input_mixer  : MMTHeliInputFilterComponent

## 覆盖用的转动惯量（千克·平方米）。
@export_category("Physics Overrides (Leave empty to use collision bounds)")
## 用标记节点位置作为重心，而不是刚体默认重心。
@export var enable_custom_com: bool = true
## 作为重心位置的标记节点。
@export var com_node: MMTCoMComponent 
## 在标记节点基础上叠加的重心偏移（机体系）。
@export var custom_com_offset: Vector3 = Vector3(0.0, 1.245, 0.0)
## 是否覆盖转动惯量。
@export var enable_custom_inertia: bool = false
## 覆盖用的转动惯量（千克·平方米）。
@export var custom_inertia: Vector3 = Vector3(0.0, 0.0, 0.0)

## 俯仰/横滚基础阻尼（牛·米 每 弧度/秒）。
@export_category("Aerodynamics & Damping")
## 机身阻力系数（随速度平方增长）。
@export var fuselage_drag_coeff   : float = 0.35
## 机身与垂尾贡献的偏航阻尼。
@export var yaw_damping_coeff     : float = 600.0
## 俯仰/横滚基础阻尼（牛·米 每 弧度/秒）。
@export var base_pitch_roll_damp  : float = 100.0
# Additional aerodynamic damping from rotor rotation. This is the physical
# source of the helicopter's self-stabilizing (weathervane) effect.
## 旋翼气动阻尼叠加入机体阻尼的比例。
@export var rotor_aero_damp_scale : float = 800.0
## 垂尾风标效应强度（机头被气流带向速度方向）。
@export var fin_yaw_stiffness     : float = 200.0
## 旋翼陀螺耦合效应的缩放。
@export var gyro_effect_scale     : float = 0.15

@export_category("Environment Wind (Phase 3)")
## 环境风开关。关闭时相对气流等于地速。
@export var wind_enabled: bool = false
## 风的吹向（度），0 = 吹向 -Z，90 = 吹向 +X。
@export_range(0.0, 359.9, 0.1) var wind_direction_deg: float = 0.0
## 基础风速（米/秒）。
@export_range(0.0, 40.0, 0.1) var wind_base_speed_mps: float = 0.0
## Optional grayscale texture: only the local strength variation, direction and
## 灰度贴图：只表达风速强弱，不表达方向。
@export var wind_modulation_texture: Texture2D = null
## 灰度贴图覆盖的世界尺寸（米）。
@export var wind_texture_span_m: float = 400.0
## 灰度贴图的滚动速度（米/秒）。
@export var wind_texture_scroll_mps: float = 6.0
## Temporal smoothing of the sampled modulation (s). Prevents a texture pixel
## 风速采样的一阶平滑时间常数（秒）。
@export_range(0.05, 5.0, 0.05) var wind_smoothing_tau_s: float = 1.0
## 阵风开关。
@export var wind_gust_enabled: bool = false
## 阵风振幅（米/秒）。
@export_range(0.0, 20.0, 0.1) var wind_gust_speed_mps: float = 0.0
## 阵风时间周期（秒）。
@export_range(1.0, 60.0, 0.5) var wind_gust_period_s: float = 6.0
## How strongly the wind couples into the aircraft. 1.0 = physically honest
## (rotor inflow / ETL / tail efficiency / drag all use the real wind speed).
## Raise it to make wind a gameplay problem, lower it to make wind cosmetic.
## 风对物理的影响倍数，1.0 为真实耦合。
@export_range(0.0, 4.0, 0.05) var wind_effect_scale: float = 1.0

var _force_components : Array[MMTForceComponentTEMP] = []
var _active_input     : MMTHeliInputState = MMTHeliInputState.new()
var _wind             : MMTWindField = MMTWindField.new()
var _wind_clock       : float = 0.0
var _col_hold         : float = 0.0
var _stop_hold        : float = 0.0
var _wind_refreshed   : bool = false

## 发动机是否已进入停机流程（OFF / SHUTTING_DOWN）。
var engine_stopped    : bool = false
## 自由轮当前是否接合（每帧从涡轴同步）。
var clutch_engaged    : bool = true
## 本次停机中自由轮是否已实际脱开（首次确认后锁存）。
var freewheel_disengaged : bool = false
## 机械刹车最大角减速度（rad/s²）。变速箱按惯量分配后分别作用于主旋翼与尾桨。
@export_range(0.5, 30.0, 0.5) var brake_max_decel_rad_s2: float = 6.0

var _dbg_drag_force   : Vector3 = Vector3.ZERO
var _dbg_pr_damp      : Vector3 = Vector3.ZERO
var _dbg_yaw_damp     : Vector3 = Vector3.ZERO
var _dbg_wind         : Vector3 = Vector3.ZERO

func set_controller_input(input_state: RefCounted) -> void:
	_active_input = input_state as MMTHeliInputState if input_state is MMTHeliInputState \
		else MMTHeliInputState.new()

func _ready() -> void:
	can_sleep    = false
	sleeping     = false
	linear_damp_mode  = RigidBody3D.DAMP_MODE_REPLACE
	linear_damp       = 0.0
	angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	angular_damp      = 0.0
	_register_force_components(self)

	if enable_custom_com:
		center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
		
		# Prioritize using the visual CoM node if available.
		if com_node:
			# Convert to the rigidbody's local coordinates to set the center of mass.
			center_of_mass = to_local(com_node.global_position)
		# Fallback for compatibility with older setups.
		elif main_rotor:
			var local_rotor_pos = to_local(main_rotor.global_position)
			center_of_mass = Vector3(local_rotor_pos.x + custom_com_offset.x, custom_com_offset.y, local_rotor_pos.z + custom_com_offset.z)
		else:
			center_of_mass = custom_com_offset

	_wire_force_ownership()

	# Phase 2C: build the allocation table from the LIVE tuning value (the SAS
	# authority lives on the filter, so a tuned authority cannot silently
	# desynchronise the table), then hand table + definition to the allocator.
	var authority: float = input_mixer.max_sas_cyclic if input_mixer else 0.85
	control_config_errors = control_allocator.configure(
			MH6ControlAllocation.definition(),
			MH6ControlAllocation.allocation_profile(authority))
	for issue in control_config_errors:
		push_error("MMTHeliBody control profile [%s] %s" % [
			String(issue.get("code", "?")), String(issue.get("message", ""))])

	_build_assembly()


## Phase 2D (2D-06 transitional binding): expresses this airframe as a
## VehicleDefinition and builds it through the SAME VehicleAssembly the second
## configuration uses. The assembly binds the nodes authored in this scene and
## records that it did not create them.
##
## A failed assembly is reported but never blocks the flight path: Phase 2D must
## not be able to brick an airframe that Phase 2B/2C already fly.
func _build_assembly() -> void:
	assembly = VehicleAssembly.new()
	assembly.configure(MH6AssemblyDefinition.definition(), self, self, null)
	assembly.register_external_node(MH6AssemblyDefinition.MODULE_TURBOSHAFT, turboshaft)
	assembly.register_external_node(MH6AssemblyDefinition.MODULE_MAIN_ROTOR, main_rotor)
	assembly.register_external_node(MH6AssemblyDefinition.MODULE_TAIL_ROTOR, tail_rotor)
	assembly.register_external_node(MH6AssemblyDefinition.MODULE_INPUT_FILTER, input_mixer)
	if transmission:
		assembly.register_support_node(MH6AssemblyDefinition.SUPPORT_TRANSMISSION, transmission)
	assembly.build()
	assembly_report = assembly.report_lines()
	if not assembly.is_ready():
		for line in assembly_report:
			if line.begins_with("ERROR"):
				push_error("MMTHeliBody assembly: %s" % line)


## Phase 2B-03: hands the rotors either the accumulator or nothing, depending on
## the mode. Called from _ready() and from set_force_application_mode(), so a test
## can flip paths at runtime without rebuilding the scene.
func _wire_force_ownership() -> void:
	var sink: VehicleForceAccumulator = force_accumulator \
			if force_application_mode == ForceApplicationMode.ACCUMULATOR else null
	if main_rotor:
		main_rotor.force_sink = sink
	if tail_rotor:
		tail_rotor.force_sink = sink


## Switches the F1-F4 application path for this airframe (A/B reference, rollback).
## Both paths share the same computation; only the application differs.
func set_force_application_mode(mode: ForceApplicationMode) -> void:
	force_application_mode = mode
	_wire_force_ownership()


func is_accumulator_mode() -> bool:
	return force_application_mode == ForceApplicationMode.ACCUMULATOR

func _register_force_components(node: Node) -> void:
	for child in node.get_children():
		if child is MMTForceComponentTEMP:
			_force_components.append(child as MMTForceComponentTEMP)
		_register_force_components(child)

func _physics_process(delta: float) -> void:
	var inp := _active_input
	_wind_clock += delta
	_sync_wind()

	# Start / shutdown are hold gestures on the collective keys: hold "up" to spool
	# the turbine from rest, hold "down" to shut it down. Nothing else may move the
	# collective while the rotor is not at speed.
	if turboshaft:
		var col_cmd: float = inp.collective_intent
		if col_cmd > 0.5:
			_col_hold += delta
			_stop_hold = 0.0
		elif col_cmd < -0.5:
			_stop_hold += delta
			_col_hold = 0.0
		else:
			_col_hold = 0.0
			_stop_hold = 0.0
		if _col_hold >= turboshaft.start_hold_seconds:
			turboshaft.request_start()
			_col_hold = 0.0
		if _stop_hold >= turboshaft.stop_hold_seconds:
			turboshaft.request_stop()
			_stop_hold = 0.0
		turboshaft.engine_state = 2 if turboshaft.run_state == turboshaft.RunState.RUNNING else 0
		engine_stopped = turboshaft.run_state == turboshaft.RunState.OFF or turboshaft.run_state == turboshaft.RunState.SHUTTING_DOWN
		if engine_stopped:
			inp.collective_intent = 0.0
		# 先更新离合器状态，刹车才能依据"自由轮是否真的脱开"来介入。
		turboshaft.process_drivetrain(delta)
		clutch_engaged = turboshaft.clutch_engaged
		if not engine_stopped:
			freewheel_disengaged = false
		elif not clutch_engaged:
			freewheel_disengaged = true

		# 停机时序：涡轮先降速 → 自由轮脱开 → 机械刹车才介入。
		# 若刹车过早介入，会把旋翼转速压低、让离合器一直保持接合，形成
		# "发动机对抗刹车"的自延长耦合，实测减速度因此永远达不到设定值。
		var brake_allowed: bool = engine_stopped and freewheel_disengaged
		if transmission:
			if brake_allowed:
				transmission.apply_rotor_brake(brake_max_decel_rad_s2, delta, true)
			else:
				transmission.release_rotor_brake()
			transmission.update_stop_state(engine_stopped, brake_allowed)

	if input_mixer and main_rotor:
		# Phase 2C steps 3-8: ONE snapshot per frame, then
		# FCS -> VehicleControlDemand -> allocator -> ActuatorCommandFrame ->
		# dispatch -> each rotor consumes its own channels.
		control_state.sample_from(self)
		control_extension.capture(self, main_rotor, tail_rotor)
		if turboshaft:
			control_extension.capture_engine(turboshaft.current_rpm)
		input_mixer.process_inputs(
			inp.collective_intent, inp.cyclic_pitch_intent,
			inp.cyclic_roll_intent, inp.yaw_pedal_intent,
			main_rotor.aero_drag_torque_magnitude,
			control_state, control_extension, delta,
			inp.control_scheme, inp.target_pitch_rad,
			inp.target_heading_rad, inp.target_bank_rad,
			inp.yaw_rate_intent, inp.pitch_rate_intent, inp.mouse_precision
		)
		_apply_control_frame(delta)


## Phase 2C: the only place that turns a demand into rotor state. LEGACY keeps the
## old direct write (A/B reference and rollback); ALLOCATOR dispatches a validated
## frame that each rotor consumes itself.
func _apply_control_frame(delta: float) -> void:
	if control_path_mode == ControlPathMode.LEGACY:
		input_mixer.apply_to_rotors(main_rotor, tail_rotor)
		return
	var frame: ActuatorCommandFrame = control_allocator.allocate(
			input_mixer.demand, control_state, delta)
	if frame == null:
		# Rotors keep last frame's command; the failure is explicit, never silent.
		control_path_error = "allocate() failed: %s" % control_allocator.last_error
		return
	if not frame.rejected_channels.is_empty():
		control_path_error = "rejected channels: %s" % str(frame.rejected_channels)
		return
	if not frame.dispatch(control_state.tick):
		control_path_error = "dispatch() refused tick %d" % control_state.tick
		return
	var main_ok: bool = main_rotor.consume_actuator_frame(frame, control_state.tick)
	var tail_ok: bool = true
	if tail_rotor:
		tail_ok = tail_rotor.consume_actuator_frame(frame, control_state.tick)
	if not main_ok or not tail_ok:
		control_path_error = "consume_actuator_frame() failed"
		return
	control_path_error = ""
	control_frames_dispatched += 1

# --- Phase 2B-02 shadow capture ----------------------------------------------
# Optional read-only sink for the F1-F4 contributions. Null in normal play; a
# test harness assigns the same recorder to the body and to both rotors.
# It never applies a force: the original apply_* calls stay untouched.
var force_shadow: MH6ForceShadowRecorder = null

func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	# Phase 2B-02: open the shadow frame before any source reports.
	# D2: `aero_drag_torque_magnitude` still holds what the FCS read during
	# _physics_process() (the value written by the previous _integrate_forces),
	# so snapshot it here, together with the tick that produced it.
	if force_shadow:
		force_shadow.begin_frame(
			Engine.get_physics_frames(), state.transform.origin,
			VehicleForceAccumulator.com_world_of(state), state.transform.basis,
			main_rotor.drag_torque_tick if main_rotor != null else -1,
			main_rotor.aero_drag_torque_magnitude if main_rotor != null else 0.0)
	# Phase 2B-03: one COM snapshot per frame, shared by every lever arm.
	var accumulator_mode: bool = is_accumulator_mode()
	var com_world: Vector3 = VehicleForceAccumulator.com_world_of(state)
	if accumulator_mode:
		force_accumulator.begin_frame(com_world)
	for comp in _force_components:
		comp.apply_custom_forces(state, state.step)

	# 刚体传动约束：两个旋翼都完成本帧积分后，直接把它们的角速度投影到
	# 同一参考轴转速，保证每个物理帧结束时齿轮关系严格成立。
	if transmission:
		transmission.project_velocities()
	# D3 evidence: the spin state the projection left behind, i.e. what the NEXT
	# frame's rotor integrator starts from.
	if force_shadow:
		if main_rotor != null:
			main_rotor.spin_vel_projected = main_rotor.spin_vel
			force_shadow.note_projection(main_rotor.spin_vel)

	var vel       : Vector3 = state.linear_velocity
	# Aerodynamics act on the airflow, not on the ground: subtract the local wind.
	# With wind disabled this is exactly `vel` (Phase 2 behaviour).
	var air_vel   : Vector3 = vel - _wind_vector_at(state.transform.origin, state.step)
	var speed     : float   = air_vel.length()
	var body_basis: Basis   = state.transform.basis
	var av        : Vector3 = state.angular_velocity

	# Fuselage drag
	_dbg_drag_force = Vector3.ZERO
	if speed > 0.2:
		_dbg_drag_force = -air_vel.normalized() * (speed * speed * fuselage_drag_coeff)
		if force_shadow:
			force_shadow.capture_force(
				MH6ForceShadowTypes.Source.FUSELAGE_DRAG,
				MH6ForceShadowTypes.Stage.BODY_AERO_STEP,
				_dbg_drag_force,
				state.transform.origin,
				true,
				{"air_speed": speed, "drag_coeff": fuselage_drag_coeff, "air_vel": air_vel})
		if accumulator_mode:
			# F4 acts at the COM: submit the real COM as the application point so
			# the lever arm resolves to exactly zero instead of being forced by a flag.
			force_accumulator.add_force(_dbg_drag_force, Vector3.ZERO, com_world,
					SOURCE_FUSELAGE_DRAG, true)
		else:
			state.apply_central_force(_dbg_drag_force)
	elif force_shadow:
		force_shadow.mark_skipped(
			MH6ForceShadowTypes.Source.FUSELAGE_DRAG,
			MH6ForceShadowTypes.Stage.BODY_AERO_STEP,
			&"below_speed_threshold")

	# Phase 2B-03: F1-F4 have all reported. The owner applies them ONCE, before
	# the legacy stabiliser torques (which stay on their own path, untouched).
	if accumulator_mode:
		force_accumulator.apply_to(state, com_world)

	# Phase 2B-02: F1-F4 have all reported; close the shadow frame here, before
	# the legacy stabiliser torques (which are deliberately not captured).
	if force_shadow:
		force_shadow.end_frame()

	# Dynamic Damping: The aircraft's damping characteristics are determined by the main rotor speed.
	var rotor_factor = 0.0
	if main_rotor:
		rotor_factor = clampf(abs(main_rotor.rotor_rpm) / maxf(main_rotor.reference_hover_rpm, 1.0), 0.0, 1.2)
	
	var current_pr_damp = base_pitch_roll_damp + (rotor_aero_damp_scale * rotor_factor * rotor_factor)

	var pitch_rate : float = av.dot(body_basis.x)
	var roll_rate  : float = av.dot(body_basis.z)
	_dbg_pr_damp = -(body_basis.x * pitch_rate + body_basis.z * roll_rate) * current_pr_damp
	state.apply_torque(_dbg_pr_damp)

	var yaw_rate   : float   = av.dot(body_basis.y)
	var forward_speed : float = maxf(air_vel.dot(-body_basis.z), 0.0)
	var fwd_factor    : float = clampf(forward_speed / 25.0, 0.0, 1.0)
	_dbg_yaw_damp = -body_basis.y * yaw_rate * (yaw_damping_coeff * (0.2 + 0.8 * fwd_factor))
	state.apply_torque(_dbg_yaw_damp)

	# Vertical fin stabilization effect at speed
	if speed > 2.0:
		var side_vel   : Vector3 = air_vel - body_basis.z * air_vel.dot(body_basis.z)
		var fin_torque : Vector3 = -body_basis.y * side_vel.dot(body_basis.x) * fin_yaw_stiffness * fwd_factor
		state.apply_torque(fin_torque)

	# Gyroscopic precession effect from the main rotor
	if main_rotor and abs(main_rotor.spin_vel) > 1.0:
		var spin_axis   : Vector3 = body_basis.y * (main_rotor.spin_vel * gyro_effect_scale)
		var gyro_torque : Vector3 = spin_axis.cross(av) * main_rotor.rotor_inertia
		state.apply_torque(gyro_torque * 0.5)


# --- Environmental wind --------------------------------------------------------

func _sync_wind() -> void:
	_wind.enabled = wind_enabled
	_wind.base_speed_mps = wind_base_speed_mps
	_wind.direction_deg = wind_direction_deg
	_wind.texture_span_m = wind_texture_span_m
	_wind.texture_scroll_mps = wind_texture_scroll_mps
	_wind.smoothing_tau = wind_smoothing_tau_s
	_wind.gust_enabled = wind_gust_enabled
	_wind.gust_speed_mps = wind_gust_speed_mps
	_wind.gust_period_s = wind_gust_period_s
	if _wind.modulation_texture != wind_modulation_texture:
		_wind.modulation_texture = wind_modulation_texture
		_wind.refresh_texture()

## World-space wind velocity at `world_pos`, already multiplied by `wind_effect_scale`.
## This is what the physics samples (fuselage drag, rotor inflow, tail efficiency).
func get_wind_at(world_pos: Vector3) -> Vector3:
	return get_wind_raw_at(world_pos) * wind_effect_scale

## Unscaled wind, for the visual gizmo and the HUD: the player should see the real
## wind, not the difficulty multiplier.
func get_wind_raw_at(world_pos: Vector3) -> Vector3:
	if not wind_enabled:
		return Vector3.ZERO
	return _wind.sample(world_pos, _wind_clock, 0.0)

## Multiplier applied to the wind the physics feels (1.0 = physically honest).
func get_wind_effect_scale() -> float:
	return wind_effect_scale

func _wind_vector_at(world_pos: Vector3, dt: float) -> Vector3:
	if not wind_enabled:
		_dbg_wind = Vector3.ZERO
		return Vector3.ZERO
	_dbg_wind = _wind.sample(world_pos, _wind_clock, dt) * wind_effect_scale
	return _dbg_wind

func get_wind_debug() -> Dictionary:
	return {
		"wind_enabled": wind_enabled,
		"wind_x": _dbg_wind.x,
		"wind_y": _dbg_wind.y,
		"wind_z": _dbg_wind.z,
		"wind_mod": _wind.get_modulation(),
		"wind_clock": _wind_clock,
	}
