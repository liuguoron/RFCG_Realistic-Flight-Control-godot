class_name CamRig
extends Node3D

## 第三人称相机骨架（Phase 2/3）。
##
## 节点结构：CameraRig(本节点，只做位置跟随) -> YawPivot -> PitchPivot
##          -> SpringArm3D -> Camera3D。
## 本节点永不带俯仰/滚转，所以地平线始终水平；航向只落在 YawPivot，
## 仰角只落在 PitchPivot，两者互不干扰。

## 相机状态机（Phase 3.2）：不是一堆互相打架的布尔量。
enum CameraState {
	CHASE,            ## 追尾：自动跟随机头航向，鼠标不驱动相机。
	FREE_LOOK,        ## 自由视角：鼠标环绕相机，航向跟随暂停。
	RETURN_TO_CHASE,  ## 松开后平滑回到追尾位。
}

signal camera_state_changed(new_state: int)

# --- Camera Control Parameters ---
## 自由视角抬头上限。
@export var max_pitch_deg: float = 45
## 自由视角低头下限。
@export var min_pitch_deg: float = -45
## 最远镜头距离。
@export var max_zoom: float = 20
## 最近镜头距离。
@export var min_zoom: float = 4
## 每格滚轮的缩放量。
@export var zoom_step: float = 2
## 拉远时相机抬升的高度。
@export var zoom_y_step: float = 0.15
## 垂直视角灵敏度（弧度/像素）。
@export var vertical_sensitivity: float = 0.002
## 水平视角灵敏度（弧度/像素）。
@export var horizontal_sensitivity: float = 0.002
## 相机相对目标的高度偏移。
@export var cam_y_offset: float = 4.0
## 相机跟随目标的平滑速度（1/秒）。
@export var cam_lerp_speed: float = 16.0
## 相机环绕并跟随的节点。
@export var cam_target: Node3D

@export_group("Framing")
## 追尾状态的默认仰角（度，正值=相机在目标上方俯视）。
@export var default_elevation_deg: float = 18.0
## 初始/默认镜头距离。
@export var default_distance: float = 8.0
## 位置跟随速度（1/秒）：越大越硬，越小越飘。
@export var position_follow_speed: float = 10.0

@export_group("Free Look")
## 自由视角俯仰下限（度），独立于追尾仰角，避免翻转/奇异点。
@export var free_look_min_pitch_deg: float = -80.0
## 自由视角俯仰上限（度）。
@export var free_look_max_pitch_deg: float = 80.0
## 松手后回到追尾位的速度（1/秒），独立于 heading_follow_rate。
@export_range(0.5, 20.0, 0.5) var free_look_return_speed: float = 4.0
## 回位判定阈值（弧度），进入后交给 CHASE 常规跟随。
@export var return_snap_angle_rad: float = 0.04

@export_group("Mouse Flight Support")
## 追尾时视野跟随航向（鼠标驾驶时开启）。
@export var heading_follow: bool = false
## 视野跟随航向的速度（1/秒）。
@export_range(1.0, 20.0, 0.5) var heading_follow_rate: float = 6.0
## 允许鼠标自由转视角（键盘模式常开；鼠标模式仅按住自由视角时）。
@export var user_look_enabled: bool = true
## 瞄准射线长度（米），供未来的机头武器/交互使用（Phase 3.3）。
@export var aim_ray_length: float = 2000.0
## 机头前向在水平面上的投影短于该值时，视为接近垂直，保留上一有效航向。
@export var heading_vertical_threshold: float = 0.15

@onready var _yaw_pivot: Node3D = get_node("YawPivot")
@onready var _pitch_pivot: Node3D = get_node("YawPivot/PitchPivot")
@onready var _spring_arm: SpringArm3D = get_node("YawPivot/PitchPivot/SpringArm3D")
@onready var _camera: Camera3D = get_node("YawPivot/PitchPivot/SpringArm3D/Camera3D")
@onready var _aim_ray: RayCast3D = get_node_or_null("YawPivot/PitchPivot/SpringArm3D/Camera3D/AimRay") as RayCast3D
@onready var _current_zoom: float = default_distance

var _current_y_offset: float = cam_y_offset
var _state: int = CameraState.FREE_LOOK
var _yaw_rad: float = 0.0
var _elevation_rad: float = 0.0
var _last_heading_rad: float = 0.0
var _position_initialized: bool = false
## 键盘驾驶模式下视角本来就是"永远自由"，不参与回位。
var _keyboard_look: bool = true

func _ready() -> void:
	# Decouples the camera rig's transform from its parent, allowing independent movement.
	self.top_level = true
	# Capture the mouse cursor on startup.
	Input.set_mouse_mode(Input.MOUSE_MODE_CAPTURED)
	add_to_group("camera_rig")

	_yaw_rad = _yaw_pivot.rotation.y
	_elevation_rad = -_pitch_pivot.rotation.x
	if _elevation_rad == 0.0:
		_elevation_rad = deg_to_rad(default_elevation_deg)
	_apply_pivots()

	# 由场景里已有的两个布尔量推导初始状态，行为与升级前一致。
	_keyboard_look = user_look_enabled or not heading_follow
	_state = CameraState.FREE_LOOK if _keyboard_look else CameraState.CHASE

	if cam_target is Node3D:
		_last_heading_rad = _heading_of_target()

	var pause_menu = get_tree().root.get_node_or_null("GlobalUI/PauseMenu")
	if pause_menu != null:
		pause_menu.visibility_changed.connect(_on_pause_menu_visibility_changed)

# ---------------------------------------------------------------- 输入归属
# 只有 FREE_LOOK 时相机才吃鼠标位移；CHASE 由飞行控制器独占（Phase 4.1）。
func _input(event: InputEvent) -> void:
	# Ignore mouse input if the cursor is not captured.
	if Input.get_mouse_mode() != Input.MOUSE_MODE_CAPTURED:
		return

	if event is InputEventMouseMotion:
		if _state != CameraState.FREE_LOOK:
			# Mouse Flight owns the mouse: it must not also orbit the view.
			return
		apply_look_delta(event.relative)

	if event is InputEventMouseButton:
		# Adjust zoom level with the mouse wheel.
		if not event.is_pressed():
			return
		# Shift+滚轮是飞行控制器的精度档，别同时改相机距离（事件归属冲突）。
		if Input.is_physical_key_pressed(KEY_SHIFT):
			return
		if event.button_index == MOUSE_BUTTON_WHEEL_UP and _current_zoom > min_zoom:
			_current_zoom -= zoom_step
			cam_y_offset -= zoom_y_step
		if event.button_index == MOUSE_BUTTON_WHEEL_DOWN and _current_zoom < max_zoom:
			_current_zoom += zoom_step
			cam_y_offset += zoom_y_step

func _physics_process(delta: float) -> void:
	# Smoothly interpolate to the target zoom level.
	_spring_arm.spring_length = lerp(_spring_arm.spring_length, _current_zoom, clampf(delta * cam_lerp_speed, 0.0, 1.0))

	var want_heading: float = _last_heading_rad
	if cam_target is Node3D:
		want_heading = _heading_of_target()

	match _state:
		CameraState.CHASE:
			_follow_heading(want_heading, heading_follow_rate, delta)
			_follow_elevation(delta, heading_follow_rate)
		CameraState.RETURN_TO_CHASE:
			_follow_heading(want_heading, free_look_return_speed, delta)
			_follow_elevation(delta, free_look_return_speed)
			var yaw_err: float = absf(angle_difference(_yaw_rad, want_heading))
			var elev_err: float = absf(_elevation_rad - deg_to_rad(default_elevation_deg))
			if yaw_err < return_snap_angle_rad and elev_err < return_snap_angle_rad:
				_set_state(CameraState.CHASE)
		CameraState.FREE_LOOK:
			# Handle camera rotation with a gamepad joystick.
			var joy_stick_input: Vector2 = Input.get_vector("cam_rotate_down", "cam_rotate_up", "cam_rotate_left", "cam_rotate_right")
			if joy_stick_input != Vector2.ZERO:
				_yaw_rad -= joy_stick_input.y * horizontal_sensitivity * 1000.0 * delta
				_elevation_rad -= joy_stick_input.x * vertical_sensitivity * 1000.0 * delta
				_clamp_elevation()

	_apply_pivots()

	# Smoothly follow the target's position with a vertical offset.
	if cam_target is Node3D:
		_current_y_offset = lerp(_current_y_offset, cam_y_offset, clampf(delta * cam_lerp_speed, 0.0, 1.0))
		var want_pos: Vector3 = (cam_target as Node3D).global_position + Vector3(0.0, _current_y_offset, 0.0)
		if _position_initialized:
			global_position = global_position.lerp(want_pos, clampf(delta * position_follow_speed, 0.0, 1.0))
		else:
			global_position = want_pos
			_position_initialized = true

# ---------------------------------------------------------------- 状态机接口
func enter_mouse_flight() -> void:
	_keyboard_look = false
	user_look_enabled = false
	heading_follow = true
	_set_state(CameraState.CHASE)

func exit_mouse_flight() -> void:
	_keyboard_look = true
	user_look_enabled = true
	heading_follow = false
	_set_state(CameraState.FREE_LOOK)

func begin_free_look() -> void:
	if _keyboard_look:
		# 键盘模式的"自由视角"本来就是常开，无需进入状态机。
		return
	_set_state(CameraState.FREE_LOOK)

func end_free_look() -> void:
	if _keyboard_look:
		return
	_set_state(CameraState.RETURN_TO_CHASE)

func cancel_free_look() -> void:
	if _keyboard_look:
		return
	_set_state(CameraState.RETURN_TO_CHASE)

func get_state() -> int:
	return _state

func is_free_look() -> bool:
	return _state == CameraState.FREE_LOOK

func get_camera() -> Camera3D:
	return _camera

## 稳定的视线方向（世界空间单位向量），与机体姿态无关。
func get_view_direction() -> Vector3:
	return -_camera.global_transform.basis.z

## 屏幕中心射线命中的世界坐标；未命中时返回沿视线方向 aim_ray_length 处的点。
func get_aim_point(max_distance: float = -1.0) -> Vector3:
	var dist: float = aim_ray_length if max_distance <= 0.0 else max_distance
	if _aim_ray != null:
		_aim_ray.target_position = Vector3(0.0, 0.0, -dist)
		_aim_ray.force_raycast_update()
		if _aim_ray.is_colliding():
			return _aim_ray.get_collision_point()
	return _camera.global_position + get_view_direction() * dist

## Swings the view directly behind the target: the camera's -Z ends up on the
## airframe's -Z, so "up the screen" is "ahead of the nose".
func align_behind(target_basis: Basis) -> void:
	_yaw_rad = _heading_from_basis(target_basis)
	_elevation_rad = deg_to_rad(default_elevation_deg)
	_apply_pivots()

## 给相机一个环视位移（像素）。鼠标事件走这里，测试也走同一条路径，
## 因此"测到的"就是"玩到的"。
func apply_look_delta(relative: Vector2) -> void:
	if _state != CameraState.FREE_LOOK:
		return
	_yaw_rad -= relative.x * horizontal_sensitivity
	_yaw_rad = wrapf(_yaw_rad, -PI, PI)
	_elevation_rad += relative.y * vertical_sensitivity
	_clamp_elevation()
	_apply_pivots()

## 当前视线水平朝向（度）。
func get_yaw_deg() -> float:
	return rad_to_deg(_yaw_rad)

## 当前仰角（度，正=相机在目标上方）。
func get_elevation_deg() -> float:
	return rad_to_deg(_elevation_rad)

# ---------------------------------------------------------------- 内部
func _set_state(new_state: int) -> void:
	if _state == new_state:
		return
	_state = new_state
	camera_state_changed.emit(_state)

func _follow_heading(want: float, rate: float, delta: float) -> void:
	_yaw_rad = lerp_angle(_yaw_rad, want, clampf(delta * rate, 0.0, 1.0))
	_yaw_rad = wrapf(_yaw_rad, -PI, PI)

func _follow_elevation(delta: float, rate: float) -> void:
	var want: float = deg_to_rad(default_elevation_deg)
	_elevation_rad = lerp(_elevation_rad, want, clampf(delta * rate, 0.0, 1.0))

func _clamp_elevation() -> void:
	var lo: float = deg_to_rad(min_pitch_deg)
	var hi: float = deg_to_rad(max_pitch_deg)
	if _state == CameraState.FREE_LOOK and not _keyboard_look:
		lo = deg_to_rad(free_look_min_pitch_deg)
		hi = deg_to_rad(free_look_max_pitch_deg)
	_elevation_rad = clampf(_elevation_rad, lo, hi)

func _apply_pivots() -> void:
	_yaw_pivot.rotation.y = _yaw_rad
	# 仰角正值=相机抬高，PitchPivot 的 +Z 要向上，故取负。
	_pitch_pivot.rotation.x = -_elevation_rad

## 航向只取机体前向在水平面上的投影；机体接近竖直时投影退化，
## 保留上一有效航向，避免相机突然甩到任意方向。
func _heading_of_target() -> float:
	if not (cam_target is Node3D):
		return _last_heading_rad
	var fwd: Vector3 = -(cam_target as Node3D).global_transform.basis.z
	var flat := Vector3(fwd.x, 0.0, fwd.z)
	if flat.length() < heading_vertical_threshold:
		return _last_heading_rad
	_last_heading_rad = atan2(-flat.x, -flat.z)
	return _last_heading_rad

func _heading_from_basis(target_basis: Basis) -> float:
	var fwd: Vector3 = -target_basis.z
	var flat := Vector3(fwd.x, 0.0, fwd.z)
	if flat.length() < heading_vertical_threshold:
		return _last_heading_rad
	return atan2(-flat.x, -flat.z)

func _on_pause_menu_visibility_changed() -> void:
	var pause_menu = get_tree().root.get_node_or_null("GlobalUI/PauseMenu")
	if pause_menu == null:
		return
	if pause_menu.visible:
		Input.set_mouse_mode(Input.MOUSE_MODE_VISIBLE)
	else:
		Input.set_mouse_mode(Input.MOUSE_MODE_CAPTURED)
