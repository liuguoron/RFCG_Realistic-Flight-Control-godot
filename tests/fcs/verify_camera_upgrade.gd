extends SceneTree

## 相机升级验收（计划书 Phase 6 / 7.1 / 7.3）。
##
## 用一个完全可控的 Node3D 当目标，直接实例化 camera_rig.tscn，
## 因此"相机看到的"和"断言测到的"是同一个骨架，不受飞行物理干扰。
## 打印 PASS/FAIL 行，报告直接引用。

const RIG_SCENE := "res://misc/camera_rig.tscn"
const FREE_LOOK_PX := 200.0        # 200 px * 0.002 rad/px = 22.92 deg
const SENS := 0.002

var _rig: Node3D = null
var _target: Node3D = null
var _cam: Camera3D = null
var _frame: int = 0
var _stage: int = 0
var _stage_frame: int = 0
var _pass: int = 0
var _fail: int = 0
var _saved_yaw: float = 0.0
var _saved_heading: float = 0.0
var _mouse_mode: int = -1


func _initialize() -> void:
	var scene: PackedScene = load(RIG_SCENE)
	_rig = scene.instantiate() as Node3D
	_target = Node3D.new()
	_target.name = "TestTarget"
	root.add_child(_target)
	_target.global_position = Vector3(10.0, 30.0, -5.0)
	_rig.set("cam_target", _target)
	root.add_child(_rig)
	_cam = _rig.get_node_or_null("YawPivot/PitchPivot/SpringArm3D/Camera3D") as Camera3D
	var guard := create_timer(180.0)
	guard.timeout.connect(func() -> void:
		print("CAMERA TIMEOUT stage=%d" % _stage)
		_finish())


func _finish() -> void:
	print("CAMERA SUMMARY pass=%d fail=%d" % [_pass, _fail])
	print("CAMERA_VERIFY DONE")
	quit()


func _check(name: String, ok: bool, detail: String) -> void:
	if ok:
		_pass += 1
		print("%s %s -> PASS" % [name, detail])
	else:
		_fail += 1
		print("%s %s -> FAIL" % [name, detail])


func _yaw() -> float:
	return float(_rig.call("get_yaw_deg"))


func _elev() -> float:
	return float(_rig.call("get_elevation_deg"))


func _state() -> int:
	return int(_rig.call("get_state"))


func _target_heading_deg() -> float:
	var fwd: Vector3 = -_target.basis.z
	var flat := Vector3(fwd.x, 0.0, fwd.z)
	if flat.length() < 0.15:
		return _saved_heading
	return rad_to_deg(atan2(-flat.x, -flat.z))


func _yaw_err_deg() -> float:
	var a: float = deg_to_rad(_yaw())
	var b: float = deg_to_rad(_target_heading_deg())
	return rad_to_deg(absf(angle_difference(a, b)))


func _next() -> void:
	_stage += 1
	_stage_frame = 0


func _physics_process(_delta: float) -> bool:
	_frame += 1
	_stage_frame += 1
	match _stage:
		0:
			if _frame < 4:
				return false
			_mouse_mode = int(Input.get_mouse_mode())
			var ok_structure: bool = _cam != null \
				and _rig.has_node("YawPivot/PitchPivot/SpringArm3D") \
				and _rig.has_node("YawPivot/PitchPivot/SpringArm3D/Camera3D/AimRay")
			_check("CAMERA_STRUCTURE", ok_structure,
				"yaw_pivot=%s pitch_pivot=%s arm=%s cam=%s aim_ray=%s" % [
					str(_rig.has_node("YawPivot")), str(_rig.has_node("YawPivot/PitchPivot")),
					str(_rig.has_node("YawPivot/PitchPivot/SpringArm3D")), str(_cam != null),
					str(_rig.has_node("YawPivot/PitchPivot/SpringArm3D/Camera3D/AimRay"))])
			print("CAMERA_ENV mouse_mode_headless=%d" % _mouse_mode)
			_next()

		1:
			# 机体大俯仰 + 大坡度：相机骨架自己不许带俯仰/滚转，地平线必须保持水平。
			if _stage_frame == 1:
				_rig.call("enter_mouse_flight")
			_target.basis = Basis.from_euler(Vector3(deg_to_rad(35.0), deg_to_rad(50.0), deg_to_rad(25.0)))
			if _stage_frame < 45:
				return false
			var rig_tilt: float = _rig.rotation.length()
			var cam_roll: float = absf(_cam.global_transform.basis.x.y)
			_check("CAMERA_HORIZON_STABLE", rig_tilt < 0.001 and cam_roll < 0.002,
				"rig_tilt=%.4f cam_roll_axis_y=%.5f heli_pitch=35.0 roll=25.0" % [rig_tilt, cam_roll])
			_check("CAMERA_CHASE_HEADING", _yaw_err_deg() < 2.0,
				"cam_yaw=%.2f heli_hdg=%.2f err=%.2f" % [_yaw(), _target_heading_deg(), _yaw_err_deg()])
			_next()

		2:
			# 换一个航向，追尾必须重新跟上。
			_target.basis = Basis.from_euler(Vector3(deg_to_rad(15.0), deg_to_rad(140.0), deg_to_rad(-10.0)))
			if _stage_frame < 90:
				return false
			_check("CAMERA_CHASE_RETARGET", _yaw_err_deg() < 2.0,
				"cam_yaw=%.2f heli_hdg=%.2f err=%.2f" % [_yaw(), _target_heading_deg(), _yaw_err_deg()])
			_next()

		3:
			# 自由视角：机体继续转头，相机视线不许被拽走。
			if _stage_frame == 1:
				_rig.call("begin_free_look")
			_saved_yaw = _yaw()
			if _stage_frame < 40:
				return false
			_target.basis = Basis.from_euler(Vector3(deg_to_rad(15.0), deg_to_rad(200.0), deg_to_rad(-10.0)))
			_check("CAMERA_FREELOOK_ENTER", _state() == 1, "state=%d (1=FREE_LOOK)" % _state())
			_next()

		4:
			if _stage_frame < 40:
				return false
			var drift: float = absf(rad_to_deg(angle_difference(deg_to_rad(_yaw()), deg_to_rad(_saved_yaw))))
			var pos_err: float = _rig.global_position.distance_to(_target.global_position)
			_check("CAMERA_FREELOOK_HOLDS_VIEW", drift < 1.0,
				"yaw_before=%.2f yaw_after=%.2f drift=%.2f heli_turned_to=%.2f" % [
					_saved_yaw, _yaw(), drift, _target_heading_deg()])
			_check("CAMERA_FREELOOK_FOLLOWS_POSITION", pos_err < 3.0,
				"rig_to_target=%.2f m" % pos_err)
			_next()

		5:
			# 自由视角里鼠标环绕：水平 200px -> -22.92deg；垂直拉到上限 -> +80deg 封顶。
			_saved_yaw = _yaw()
			_rig.call("apply_look_delta", Vector2(FREE_LOOK_PX, 0.0))
			var d_yaw: float = rad_to_deg(angle_difference(deg_to_rad(_yaw()), deg_to_rad(_saved_yaw)))
			var want: float = rad_to_deg(FREE_LOOK_PX * SENS)
			_check("CAMERA_FREELOOK_ORBIT", absf(absf(d_yaw) - want) < 1.0,
				"dx=%.1f d_yaw=%.2f want=%.2f" % [FREE_LOOK_PX, d_yaw, want])
			_rig.call("apply_look_delta", Vector2(0.0, 5000.0))
			var max_elev: float = float(_rig.get("free_look_max_pitch_deg"))
			_check("CAMERA_FREELOOK_PITCH_CLAMP", absf(_elev() - max_elev) < 0.5,
				"elev=%.2f max=%.2f" % [_elev(), max_elev])
			_rig.call("apply_look_delta", Vector2(0.0, -5000.0))
			var min_elev: float = float(_rig.get("free_look_min_pitch_deg"))
			_check("CAMERA_FREELOOK_PITCH_CLAMP_MIN", absf(_elev() - min_elev) < 0.5,
				"elev=%.2f min=%.2f" % [_elev(), min_elev])
			_next()

		6:
			# 松手回位：朝机头、回到默认仰角、不跳变。
			if _stage_frame == 1:
				_saved_yaw = _yaw()
				_rig.call("end_free_look")
			if _stage_frame < 200:
				return false
			var default_elev: float = float(_rig.get("default_elevation_deg"))
			_check("CAMERA_RETURN_TO_CHASE", _state() == 0, "state=%d (0=CHASE)" % _state())
			_check("CAMERA_RETURN_ALIGN", _yaw_err_deg() < 3.0,
				"cam_yaw=%.2f heli_hdg=%.2f err=%.2f" % [_yaw(), _target_heading_deg(), _yaw_err_deg()])
			_check("CAMERA_RETURN_ELEVATION", absf(_elev() - default_elev) < 1.0,
				"elev=%.2f default=%.2f" % [_elev(), default_elev])
			_next()

		7:
			# 键盘模式：鼠标自由转视角、不跟航向、不回位。
			if _stage_frame == 1:
				_rig.call("exit_mouse_flight")
			_saved_yaw = _yaw()
			var look_on: bool = bool(_rig.get("user_look_enabled"))
			var follow_off: bool = not bool(_rig.get("heading_follow"))
			_rig.call("apply_look_delta", Vector2(100.0, 0.0))
			var moved: float = rad_to_deg(angle_difference(deg_to_rad(_yaw()), deg_to_rad(_saved_yaw)))
			_target.basis = Basis.from_euler(Vector3(deg_to_rad(5.0), deg_to_rad(300.0), deg_to_rad(0.0)))
			_saved_yaw = _yaw()
			_check("CAMERA_KEYBOARD_LOOK", look_on and follow_off and absf(absf(moved) - 11.46) < 1.0,
				"look=%s follow=%s d_yaw=%.2f" % [str(look_on), str(follow_off), moved])
			_next()

		8:
			if _stage_frame < 60:
				return false
			var drift: float = absf(rad_to_deg(angle_difference(deg_to_rad(_yaw()), deg_to_rad(_saved_yaw))))
			_check("CAMERA_KEYBOARD_NO_FOLLOW", drift < 1.0,
				"yaw=%.2f kept_from=%.2f drift=%.2f heli_hdg=%.2f" % [
					_yaw(), _saved_yaw, drift, _target_heading_deg()])
			_next()

		9:
			# 接近竖直：水平投影退化时必须保留上一有效航向，不许甩、不許 NaN。
			_rig.call("enter_mouse_flight")
			_target.basis = Basis.from_euler(Vector3(deg_to_rad(0.0), deg_to_rad(300.0), deg_to_rad(0.0)))
			_saved_heading = _target_heading_deg()
			if _stage_frame < 120:
				return false
			_saved_yaw = _yaw()
			_check("CAMERA_VERTICAL_PREP", _yaw_err_deg() < 3.0,
				"cam_yaw=%.2f heli_hdg=%.2f" % [_yaw(), _target_heading_deg()])
			# 俯仰 85 度：水平投影只剩 0.087，低于 0.15 的退化阈值。
			_target.basis = Basis.from_euler(Vector3(deg_to_rad(85.0), deg_to_rad(300.0), deg_to_rad(0.0)))
			_next()

		10:
			if _stage_frame < 40:
				return false
			var kept: float = absf(rad_to_deg(angle_difference(deg_to_rad(_yaw()), deg_to_rad(_saved_yaw))))
			var finite: bool = is_finite(_yaw()) and is_finite(_elev())
			_check("CAMERA_VERTICAL_HEADING_HELD", kept < 5.0 and finite,
				"yaw_before=%.2f yaw_now=%.2f drift=%.2f finite=%s" % [_saved_yaw, _yaw(), kept, str(finite)])
			_next()

		11:
			# 瞄准射线（Phase 3.3）：给未来的机头武器留接口。
			var dir: Vector3 = _rig.call("get_view_direction") as Vector3
			var aim: Vector3 = _rig.call("get_aim_point") as Vector3
			var cam_pos: Vector3 = _cam.global_position
			_check("CAMERA_AIM_RAY", absf(dir.length() - 1.0) < 0.02 and aim.is_finite() \
					and aim.distance_to(cam_pos) > 1.0,
				"dir_len=%.3f aim_dist=%.1f" % [dir.length(), aim.distance_to(cam_pos)])
			_finish()

	return false
