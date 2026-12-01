# res://vehicle/mmt_heli_player_controller.gd
extends MMTBaseController
class_name MMTHeliPlayerController

## Direct keyboard control, plus the optional Mouse Flight scheme.
##
## Keyboard (default): the sticks write cyclic / pedal intent and the FCS treats
## them exactly as it always has.
##
## Mouse Flight V1 (`control_scheme = MOUSE`): the mouse moves a *target attitude*
## (pitch + heading), A/D hold a bank target, W/S drive the ordinary collective
## chain. The controller only produces targets; the FCS cascade does the flying.
## Both schemes go through the same `MMTHeliInputState`, so nothing downstream
## needs to know which one is active.

@export_group("Input Actions")
## 前推摇杆（低头/前进）对应的输入动作。
@export var action_pitch_fwd   : String = "pitch_fwd"
## 后拉摇杆（抬头/后退）对应的输入动作。
@export var action_pitch_back  : String = "pitch_back"
## 左横滚对应的输入动作。
@export var action_roll_left   : String = "roll_left"
## 右横滚对应的输入动作。
@export var action_roll_right  : String = "roll_right"
## 左偏航对应的输入动作。
@export var action_yaw_left    : String = "yaw_left"
## 右偏航对应的输入动作。
@export var action_yaw_right   : String = "yaw_right"
## 增加总距（上升）对应的输入动作。
@export var action_col_up      : String = "collective_up"
## 减小总距（下降）对应的输入动作。
@export var action_col_down    : String = "collective_down"

@export_group("Control Scheme")
## 键盘 = 摇杆直控；鼠标 = 鼠标给目标姿态（GTA 式偏航）。
@export_enum("Keyboard", "Mouse") var control_scheme: int = 0
## 切换输入方案的按键（默认 M）。
@export var toggle_scheme_key: Key = KEY_M
## Collective keys while the mouse is flying. W/S are free because the mouse owns
## 鼠标方案下增加总距的按键（默认 W）。
@export var mouse_key_col_up: Key = KEY_W
## 鼠标方案下减小总距的按键（默认 S）。
@export var mouse_key_col_down: Key = KEY_S
## 按住此键把鼠标输入缩放到「精度」档，用于狭窄地形的微操（默认 Shift）。
@export var mouse_precision_key: Key = KEY_SHIFT
## 精度档的输入缩放（0.50 = 灵敏度与角度上限都降到 50%）。
@export_range(0.05, 1.0, 0.05) var mouse_precision_scale: float = 0.50
## 按住精度键滚动滚轮，可在这个区间内实时选择精度档（0.2-0.8）。
@export_range(0.05, 1.0, 0.05) var mouse_precision_min: float = 0.20
@export_range(0.05, 1.0, 0.05) var mouse_precision_max: float = 0.80
## 滚轮每格的精度变化量。
@export_range(0.01, 0.20, 0.01) var mouse_precision_step: float = 0.05
## 俯仰目标的变化速率上限（度/秒）。鼠标甩一下是"滑过去"，不是瞬间到位。
@export_range(5.0, 120.0, 1.0) var mouse_pitch_rate_limit_dps: float = 25.0

@export_group("Mouse Flight")
## 每 100 像素水平位移对应的航向角度（度）。
@export_range(1.0, 30.0, 0.5) var mouse_yaw_sensitivity: float = 15.0
## 每 100 像素垂直位移对应的俯仰角度（度）。
@export_range(1.0, 30.0, 0.5) var mouse_pitch_sensitivity: float = 12.0
## 垂直方向反转（飞行模拟习惯）。
@export var mouse_invert_pitch: bool = false
## 鼠标驾驶的俯仰范围上限（度）。
@export_range(5.0, 60.0, 1.0) var mouse_pitch_limit_deg: float = 45.0
## 鼠标驾驶的最大坡度（度）。
@export_range(5.0, 60.0, 1.0) var mouse_max_bank_deg: float = 35.0
## 坡度目标的变化速率（度/秒）。
@export_range(5.0, 120.0, 5.0) var mouse_bank_slew_dps: float = 35.0
## 鼠标可指令的偏航角速度上限（度/秒）。
@export_range(20.0, 240.0, 5.0) var mouse_yaw_rate_limit_dps: float = 60.0
## 松开 A/D 后坡度回平速率（度/秒）。
@export_range(1.0, 60.0, 0.5) var mouse_bank_return_dps: float = 25.0
## Capture the cursor while flying. Off = the mouse still works but the pointer
## 飞行时捕获鼠标指针。
@export var mouse_capture_enabled: bool = true

@export_group("Camera")
## 按住该动作（默认鼠标右键）进入自由视角：鼠标环绕相机，不再驾驶机体。
@export var action_free_look: String = "camera_free_look"
## 关闭后鼠标方案里按住右键不会进入自由视角。
@export var free_look_enabled: bool = true

var mouse_input: MMTCFSMouseFlightInput = MMTCFSMouseFlightInput.new()

var _scheme_active: bool = false
## 自由视角按住状态：为真时鼠标位移只给相机，机体姿态目标冻结。
var _free_look_active: bool = false
## 运行时精度档（滚轮可调），初始化自 mouse_precision_scale。
var _precision_scale: float = -1.0


func _create_input_state() -> RefCounted:
	return MMTHeliInputState.new()


func _ready() -> void:
	super()
	_scheme_active = control_scheme == MMTHeliInputState.Scheme.MOUSE
	if _scheme_active:
		_set_captured(true)


func _compute_input(delta: float) -> void:
	var state := _input_state as MMTHeliInputState
	if not state:
		return

	state.engine_run = true

	if control_scheme == MMTHeliInputState.Scheme.MOUSE:
		_compute_mouse_input(state, delta)
		return

	# Cyclic and yaw inputs are for attitude control and auto-center.
	state.control_scheme = MMTHeliInputState.Scheme.KEYBOARD
	state.cyclic_pitch_intent = Input.get_axis(action_pitch_back, action_pitch_fwd)
	state.cyclic_roll_intent  = Input.get_axis(action_roll_left,  action_roll_right)
	state.yaw_pedal_intent    = Input.get_axis(action_yaw_left,   action_yaw_right)

	# Collective input directly maps to the axis value. It is not cumulative,
	# providing immediate and absolute control (-1 for down, +1 for up).
	state.collective_intent = Input.get_axis(action_col_down, action_col_up)


func _compute_mouse_input(state: MMTHeliInputState, delta: float) -> void:
	state.control_scheme = MMTHeliInputState.Scheme.MOUSE

	# A/D hold-to-bank; the module slews the bank target and returns it to level.
	# Attitude roll is positive to the LEFT (asin(basis.x.y)), while the action
	# axis is positive to the right - so the bank axis is negated here.
	var bank_axis: float = -Input.get_axis(action_roll_left, action_roll_right)
	mouse_input.set_bank_axis(bank_axis)
	if _precision_scale < 0.0:
		_precision_scale = mouse_precision_scale
	var precision: float = _precision_scale if Input.is_physical_key_pressed(mouse_precision_key) else 1.0
	state.mouse_precision = precision
	# 自由视角期间鼠标归相机：灵敏度置零，只让 A/D 坡度继续生效。
	var yaw_sens: float = 0.0 if _free_look_active else mouse_yaw_sensitivity * precision
	var pitch_sens: float = 0.0 if _free_look_active else mouse_pitch_sensitivity * precision
	mouse_input.apply(
		delta,
		yaw_sens,
		pitch_sens,
		mouse_invert_pitch,
		_pitch_gate_deg(precision),
		mouse_max_bank_deg * precision,
		mouse_bank_slew_dps * precision,
		mouse_bank_return_dps * precision,
		mouse_yaw_rate_limit_dps * precision,
		mouse_pitch_rate_limit_dps * precision
	)

	state.target_pitch_rad = mouse_input.target_pitch_rad
	state.target_heading_rad = mouse_input.target_heading_rad
	state.target_bank_rad = mouse_input.target_bank_rad
	state.yaw_rate_intent = mouse_input.yaw_rate_rad
	state.pitch_rate_intent = mouse_input.pitch_rate_rad

	# The mouse owns pitch/roll/yaw targets, so no stick intent is published:
	# `is_neutral_stick` stays true and the FCS stays out of the velocity loop.
	state.cyclic_pitch_intent = 0.0
	state.cyclic_roll_intent = 0.0
	state.yaw_pedal_intent = 0.0

	var col_axis: float = Input.get_axis(action_col_down, action_col_up)
	var key_up: bool = Input.is_physical_key_pressed(mouse_key_col_up)
	var key_down: bool = Input.is_physical_key_pressed(mouse_key_col_down)
	if key_up and not key_down:
		col_axis = 1.0
	elif key_down and not key_up:
		col_axis = -1.0
	state.collective_intent = col_axis


func _input(event: InputEvent) -> void:
	# Shift + wheel = live precision dial. The dial only changes how much control
	# authority the hand gets; it never touches lift, power or the physics.
	if _precision_scale < 0.0:
		_precision_scale = mouse_precision_scale
	if event is InputEventMouseButton and event.pressed \
		and Input.is_physical_key_pressed(mouse_precision_key):
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			_precision_scale = minf(_precision_scale + mouse_precision_step, mouse_precision_max)
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			_precision_scale = maxf(_precision_scale - mouse_precision_step, mouse_precision_min)
		print("[precision] %.0f%%" % (_precision_scale * 100.0))
		get_viewport().set_input_as_handled()
		return
	if event is InputEventKey and event.pressed and not event.echo:
		if event.keycode == toggle_scheme_key:
			control_scheme = MMTHeliInputState.Scheme.KEYBOARD \
				if control_scheme == MMTHeliInputState.Scheme.MOUSE \
				else MMTHeliInputState.Scheme.MOUSE
			_on_scheme_changed()
			get_viewport().set_input_as_handled()
			return

	if control_scheme != MMTHeliInputState.Scheme.MOUSE:
		return

	# 自由视角是"按住"型动作：按下时鼠标交给相机，松开回到追尾。
	# 事件在这里就被吃掉，因此同一次鼠标位移绝不会既给相机又给飞行控制。
	if free_look_enabled and InputMap.has_action(action_free_look) \
		and event.is_action(action_free_look) \
		and Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		if event.is_pressed():
			_begin_free_look()
		else:
			_end_free_look()
		get_viewport().set_input_as_handled()
		return
	if _free_look_active:
		return

	if event is InputEventMouseMotion and Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		# screen_relative is unaffected by content scaling, which `relative` is not.
		mouse_input.accumulate_pixels(event.screen_relative)


func _notification(what: int) -> void:
	if what != MainLoop.NOTIFICATION_APPLICATION_FOCUS_OUT:
		return
	# 失焦时按住键的"按下"事件永远收不到"松开"，必须主动清掉，
	# 否则相机可能卡在自由视角里且机体不再吃鼠标。
	_end_free_look()
	var actions: Array = [
		action_pitch_fwd, action_pitch_back,
		action_roll_left, action_roll_right,
		action_yaw_left, action_yaw_right,
		action_col_up, action_col_down,
	]
	for action in actions:
		if InputMap.has_action(action):
			Input.action_release(action)


## Switching schemes must never kick the airframe: the new scheme starts from the
## attitude the aircraft actually has, so the first frame's target equals reality.
func _on_scheme_changed() -> void:
	_scheme_active = control_scheme == MMTHeliInputState.Scheme.MOUSE
	if not _scheme_active and _free_look_active:
		_free_look_active = false
	# 两种方案都需要锁住指针：键盘模式要把鼠标交给自由观察的相机，鼠标模式
	# 要把它交给飞行控制。以前这里传的是 `_scheme_active`，切回键盘就把指针
	# 放了出来，相机取不到鼠标，只能按 ESC 开关一次暂停菜单才重新捕获。
	# 唯一有权释放指针的是暂停菜单（它会把 tree 暂停）。
	_set_captured(not get_tree().paused)
	_sync_camera(_scheme_active)
	if target_vehicle is Node3D:
		var basis: Basis = (target_vehicle as Node3D).global_transform.basis
		var fwd: Vector3 = -basis.z
		var pitch: float = asin(clampf(-basis.z.y, -1.0, 1.0))
		var bank: float = asin(clampf(basis.x.y, -1.0, 1.0))
		mouse_input.reset(pitch, atan2(fwd.x, -fwd.z), bank)
	print("[input] scheme = ", "MOUSE" if _scheme_active else "KEYBOARD")


func _set_captured(captured: bool) -> void:
	if not mouse_capture_enabled:
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
		return
	Input.mouse_mode = Input.MOUSE_MODE_CAPTURED if captured else Input.MOUSE_MODE_VISIBLE


## Mouse Flight owns the mouse, so the camera can no longer be orbited by hand.
## Snap it directly behind the nose on entry - otherwise the pilot flies the whole
## session with the view at whatever angle it happened to be at - and let the rig
## track the heading from then on.
func _sync_camera(mouse_active: bool) -> void:
	var rig: Node = get_tree().get_first_node_in_group("camera_rig")
	if rig == null:
		return
	if rig.has_method("enter_mouse_flight") and rig.has_method("exit_mouse_flight"):
		if mouse_active:
			rig.call("enter_mouse_flight")
			if target_vehicle is Node3D and rig.has_method("align_behind"):
				rig.call("align_behind", (target_vehicle as Node3D).global_transform.basis)
		else:
			rig.call("exit_mouse_flight")
		return
	# 兼容旧相机骨架（没有状态机接口）。
	rig.set("heading_follow", mouse_active)
	rig.set("user_look_enabled", not mouse_active)
	if mouse_active and rig.has_method("align_behind") and target_vehicle is Node3D:
		rig.call("align_behind", (target_vehicle as Node3D).global_transform.basis)


## 按住自由视角：鼠标归相机，飞行目标冻结在当前姿态。
func _begin_free_look() -> void:
	if _free_look_active:
		return
	_free_look_active = true
	_set_camera_free_look(true)


func _end_free_look() -> void:
	if not _free_look_active:
		return
	_free_look_active = false
	_set_camera_free_look(false)


func _set_camera_free_look(active: bool) -> void:
	var rig: Node = get_tree().get_first_node_in_group("camera_rig")
	if rig == null:
		return
	if active and rig.has_method("begin_free_look"):
		rig.call("begin_free_look")
	elif not active and rig.has_method("end_free_look"):
		rig.call("end_free_look")


func is_free_looking() -> bool:
	return _free_look_active


## 鼠标目标俯仰的真正闸门 = FCS 的姿态限制（max_thrust_tilt_deg 与
## mouse_pitch_rate_limit_deg 的较小值）。鼠标模块自己的 mouse_pitch_limit_deg
## 只能等于它，否则会攒下一段"幻影目标位移"，到达限位后往回推先要还债，
## 表现为"到限位后反向没反应"（计划书 Case B）。
func _pitch_gate_deg(precision: float) -> float:
	if target_vehicle is Node:
		var mixer = (target_vehicle as Node).get("input_mixer")
		if mixer is Node and (mixer as Node).has_method("mouse_pitch_gate_rad"):
			return rad_to_deg(float((mixer as Node).call("mouse_pitch_gate_rad"))) * clampf(precision, 0.05, 1.0)
	return mouse_pitch_limit_deg








