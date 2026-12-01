# res://vehicle/mmt_turboshaft_component.gd
extends Node
class_name MMTTurboshaftComponent

@export_category("Connections")
@export var output_node: Node

@export_category("Turboshaft Specs")
@export var target_rpm: float = 6000.0
@export var max_torque: float = 600.0
@export var engine_inertia: float = 1.5
@export var internal_drag: float = 15.0

## Engine state switch (0=Off, 1=Idle, 2=Flight).
@export_enum("Off:0", "Idle:1", "Flight:2") var engine_state: int = 2

@export_category("Start / Shutdown")
## 长按总距增高键多久触发启动（秒）。
@export var start_hold_seconds: float = 3.0
## 长按总距降低键多久触发停机（秒）。
@export var stop_hold_seconds: float = 4.0
## 启动时转速爬升速率（RPM/秒）。
@export var start_rate_rpm: float = 1400.0
## 停机时转速下降速率（RPM/秒）。
@export var shutdown_rate_rpm: float = 2200.0

enum RunState { OFF, STARTING, RUNNING, SHUTTING_DOWN }
var run_state: int = RunState.OFF
var _rpm_command: float = 0.0
## 发动机自身转速（与旋翼解耦后独立下降）。
var engine_spool_rpm: float = 0.0
## 变速箱输入端折算回来的旋翼侧转速。
var rotor_feedback_rpm: float = 0.0
## 自由轮离合器状态：为真时动力由发动机流向旋翼。
var clutch_engaged: bool = false
var clutch_locked: bool = false
var debug_spool: bool = false

var current_rpm: float = 0.0
var _governor_throttle: float = 0.0

# The drivetrain simulation is a two-pass process.
# This function handles both passes for the engine node.
func process_drivetrain(dt: float) -> void:
	# Pass 1: Get RPM feedback from the downstream node (e.g., transmission).
	var feedback_rpm = current_rpm
	if output_node and output_node.has_method("get_feedback_rpm"):
		feedback_rpm = output_node.get_feedback_rpm(current_rpm, dt)
	rotor_feedback_rpm = maxf(feedback_rpm, 0.0)

	# Freewheeling (sprag) clutch: drive flows engine -> rotor only. As soon as the
	# rotor is turning faster than the engine the sprags release and the rotor spins
	# free, so its inertia never back-drives the turbine.
	# STARTING counts as driven: the engine is already producing torque on the ramp,
	# so the freewheel must be allowed to lock from the first frame. If the clutch
	# waits for RUNNING it spins the turbine up to idle with the rotor at rest and
	# then dumps the whole spool when the state flips - the start shows up as
	# 0 -> 6000 (rotor still) -> 0 -> 6000 (rotor turning).
	if run_state == RunState.RUNNING or run_state == RunState.STARTING:
		if not clutch_locked and rotor_feedback_rpm <= engine_spool_rpm * 1.01:
			clutch_locked = true
		clutch_engaged = clutch_locked
	else:
		clutch_locked = false
		clutch_engaged = false

	if clutch_engaged:
		current_rpm = rotor_feedback_rpm
	else:
		# Disengaged: the turbine coasts on its own spool, it is not tied to the
		# rotor any more.
		current_rpm = move_toward(current_rpm, _rpm_command, shutdown_rate_rpm * dt)
	engine_spool_rpm = current_rpm


	# A simple proportional governor to maintain the target RPM.
	# Start / shutdown is a RPM ramp, not a governor target: the rotor must spin
	# up from rest and coast down to rest instead of snapping between states.
	match run_state:
		RunState.OFF:
			_rpm_command = 0.0
		RunState.STARTING:
			_rpm_command = minf(_rpm_command + start_rate_rpm * dt, target_rpm)
			if _rpm_command >= target_rpm * 0.999:
				run_state = RunState.RUNNING
		RunState.SHUTTING_DOWN:
			_rpm_command = maxf(_rpm_command - shutdown_rate_rpm * dt, 0.0)
			if _rpm_command <= 0.0:
				run_state = RunState.OFF
		RunState.RUNNING:
			_rpm_command = target_rpm

	var rpm_target = _rpm_command

	
	var rpm_error = rpm_target - current_rpm
	if rpm_error > 0:
		# Increase fuel flow (throttle) if RPM drops.
		_governor_throttle = clamp(rpm_error / 200.0, 0.0, 1.0)
	else:
		_governor_throttle = 0.0

	var out_torque = (max_torque * _governor_throttle) - internal_drag
	if not clutch_engaged:
		out_torque = 0.0
	# Apply engine braking, but cap it to prevent excessive negative torque during autorotation.
	out_torque = max(out_torque, -internal_drag * 2.0)
	# Shutdown is a brake, not a coast - but only while there is still something to
	# brake. A resting engine must not hold a constant negative torque on the
	# drivetrain: that back-drives the tail rotor and makes the airframe yaw.
	# Stage 1 isolation: the turbine must not pull on the drivetrain while it spins
	# down. Fuel is cut, the rotor keeps its own inertia.
	if run_state == RunState.SHUTTING_DOWN or run_state == RunState.OFF:
		out_torque = 0.0

	# Pass 2: Push the calculated torque down to the next node in the drivetrain.
	if output_node and output_node.has_method("push_drive_torque"):
		# Released clutch: the engine contributes no inertia to the rotor side.
		# The transmission keeps the main/tail synchronization alive regardless.
		var push_inertia: float = engine_inertia if clutch_engaged else 0.0
		output_node.push_drive_torque(out_torque, push_inertia, dt)

## 外部（机体/控制器）请求启动。
func request_start() -> void:
	if run_state == RunState.OFF or run_state == RunState.SHUTTING_DOWN:
		run_state = RunState.STARTING

## 外部请求停机。
func request_stop() -> void:
	if run_state == RunState.RUNNING or run_state == RunState.STARTING:
		run_state = RunState.SHUTTING_DOWN

func is_running() -> bool:
	return run_state == RunState.RUNNING

func get_run_state_name() -> String:
	return ["OFF", "STARTING", "RUNNING", "SHUTDOWN"][run_state]

func get_debug_info() -> Dictionary:
	var net_torque = (max_torque * _governor_throttle) - internal_drag
	net_torque = max(net_torque, -internal_drag * 2.0)
	
	return {
		"rpm": current_rpm,
		"target_rpm": target_rpm,
		"governor": _governor_throttle,
		"torque": net_torque,
		"run_state": run_state,
		"run_state_name": get_run_state_name(),
		"rpm_command": _rpm_command
	}














