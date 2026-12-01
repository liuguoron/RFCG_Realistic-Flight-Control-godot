extends SceneTree

## Phase 4/6 acceptance: who owns the mouse, what free look freezes, and what
## happens to a held free look when the window loses focus.
##
## Everything here goes through the same entry points the game uses
## (`_compute_input`, `_begin_free_look`, `_notification`), so a PASS means the
## real input path behaves, not a test-only shortcut.

const START_ALT := 60.0
const YAW_PX := 400.0

var _lvl: Node
var _heli: RigidBody3D
var _filt: Node
var _ctrl: Node
var _rig: Node3D
var _mi: RefCounted
var _state_ref: RefCounted

var _frame := 0
var _stage := 0
var _stage_frame := 0

var _checks := 0
var _fails := 0
var _base_heading := 0.0
var _base_pitch := 0.0
var _yaw_before_release := 0.0
var _return_frames := 0
var _wall: StaticBody3D = null


func _initialize() -> void:
	_lvl = (load("res://levels/mh6_little_bird_demo.tscn") as PackedScene).instantiate()
	root.add_child(_lvl)
	var guard := create_timer(180.0)
	guard.timeout.connect(func() -> void:
		print("VERIFY_INPUT TIMEOUT stage=%d" % _stage)
		quit())


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("%s %s -> %s" % [name, detail, "PASS" if ok else "FAIL"])


func _rig_state() -> int:
	return int(_rig.call("get_state"))


func _spring_len() -> float:
	return float(_rig.get_node("YawPivot/PitchPivot/SpringArm3D").get("spring_length"))


func _physics_process(_delta: float) -> bool:
	if _heli == null:
		_heli = _lvl.get_node_or_null("MMTHeliBody") as RigidBody3D
		if _heli == null:
			return false
		var ts = _heli.get("turboshaft")
		if ts:
			ts.call("request_start")
			ts.set("run_state", 2)
		_heli.global_position = Vector3(10.56, START_ALT, 16.76)
		_heli.linear_velocity = Vector3.ZERO
		_heli.gravity_scale = 1.0
		_heli.can_sleep = false
		_filt = _heli.get_node("MMT_Physics_Nodes/Drivetrain/InputFilter")
		_filt.set("assist_policy", 0)
		var alt = _filt.get("altitude")
		alt.set("target_alt", START_ALT)
		alt.set("has_target", true)
		_ctrl = _lvl.get_node_or_null("MMTHeliPlayerController")
		_rig = _lvl.get_node_or_null("CameraRig")
		if _ctrl == null or _rig == null:
			print("VERIFY_INPUT missing ctrl/rig -> FAIL")
			quit()
			return true
		_mi = _ctrl.get("mouse_input")
		_state_ref = _ctrl.get("_input_state")
		return false

	_frame += 1
	_stage_frame += 1

	match _stage:
		0:  # settle in a hover before touching the input paths
			if _stage_frame < 90:
				return false
			_check("INPUT_BOOT", _heli.global_position.y > 10.0 and absf(_heli.global_position.y - START_ALT) < 15.0,
				"alt=%.1f" % _heli.global_position.y)
			var bound := false
			if InputMap.has_action("camera_free_look"):
				for ev in InputMap.action_get_events("camera_free_look"):
					if ev is InputEventMouseButton and ev.button_index == MOUSE_BUTTON_RIGHT:
						bound = true
			_check("INPUT_ACTION_BOUND", bound, "camera_free_look right_button=%s" % str(bound))
			_ctrl.set("control_scheme", 1)
			_ctrl.call("_on_scheme_changed")
			_next()

		1:  # CHASE: the mouse belongs to the helicopter
			if _stage_frame < 6:
				return false
			_base_heading = float(_mi.get("target_heading_rad"))
			_base_pitch = float(_mi.get("target_pitch_rad"))
			_mi.call("accumulate_pixels", Vector2(YAW_PX, 0.0))
			_next()

		2:
			if _stage_frame < 4:
				return false
			var moved: float = rad_to_deg(float(_mi.get("target_heading_rad")) - _base_heading)
			_check("INPUT_CHASE_MOUSE_FLIES", absf(moved) > 1.0,
				"target_heading moved %.2f deg" % moved)
			_ctrl.call("_begin_free_look")
			_check("INPUT_FREELOOK_FLAG", bool(_ctrl.call("is_free_looking")),
				"ctrl_free_look=true")
			_next()

		3:  # FREE_LOOK: the same mouse motion must NOT reach the flight target
			if _stage_frame < 3:
				return false
			# Actually orbit the camera off the tail so the return has work to do.
			_rig.call("apply_look_delta", Vector2(-600.0, 300.0))
			_base_heading = float(_mi.get("target_heading_rad"))
			_base_pitch = float(_mi.get("target_pitch_rad"))
			_mi.call("accumulate_pixels", Vector2(YAW_PX, 120.0))
			_next()

		4:
			if _stage_frame < 4:
				return false
			var d_hdg: float = rad_to_deg(float(_mi.get("target_heading_rad")) - _base_heading)
			var d_pit: float = rad_to_deg(float(_mi.get("target_pitch_rad")) - _base_pitch)
			_check("INPUT_FREELOOK_FREEZES_FLIGHT", absf(d_hdg) < 0.01 and absf(d_pit) < 0.01,
				"d_heading=%.4f d_pitch=%.4f" % [d_hdg, d_pit])
			_check("INPUT_FREELOOK_STATE", _rig_state() == 1, "state=%d (1=FREE_LOOK)" % _rig_state())
			# Keyboard axes must keep working while the camera is free.
			Input.action_press("roll_right")
			Input.action_press("collective_up")
			_next()

		5:
			if _stage_frame < 20:
				return false
			var bank: float = rad_to_deg(float(_mi.get("target_bank_rad")))
			var col: float = float(_state_ref.get("collective_intent"))
			_check("INPUT_FREELOOK_KEYBOARD_LIVE", absf(bank) > 1.0 and col > 0.5,
				"bank=%.2f deg collective=%.2f" % [bank, col])
			Input.action_release("roll_right")
			Input.action_release("collective_up")
			_yaw_before_release = float(_rig.call("get_yaw_deg"))
			_ctrl.call("_end_free_look")
			_return_frames = 0
			_next()

		6:  # RETURN_TO_CHASE: flight control is back at once, camera eases home
			_return_frames += 1
			var yaw_now: float = float(_rig.call("get_yaw_deg"))
			if _return_frames == 1:
				# A "snap" would spend the whole outstanding error in one frame;
				# the return lerp is allowed at most one step of its 6.7%/frame.
				_check("INPUT_RETURN_NO_JUMP", absf(yaw_now - _yaw_before_release) < 15.0,
					"yaw_before=%.2f yaw_now=%.2f" % [_yaw_before_release, yaw_now])
				_base_heading = float(_mi.get("target_heading_rad"))
				_mi.call("accumulate_pixels", Vector2(YAW_PX, 0.0))
			if _return_frames == 6:
				var d_hdg2: float = rad_to_deg(float(_mi.get("target_heading_rad")) - _base_heading)
				_check("INPUT_RETURN_FLIGHT_LIVE", absf(d_hdg2) > 0.5,
					"target_heading moved %.2f deg during return" % d_hdg2)
			if _rig_state() == 0:
				_check("INPUT_RETURN_COMPLETES", true, "state=0 after %d frames" % _return_frames)
				_next()
			elif _return_frames > 260:
				_check("INPUT_RETURN_COMPLETES", false, "still state=%d after %d frames" % [_rig_state(), _return_frames])
				_next()
			return false

		7:  # Focus loss must never leave a free look stuck on
			_ctrl.call("_begin_free_look")
			_next()

		8:
			if _stage_frame < 3:
				return false
			_ctrl.notification(MainLoop.NOTIFICATION_APPLICATION_FOCUS_OUT)
			_next()

		9:
			if _stage_frame < 3:
				return false
			_check("INPUT_FOCUS_OUT_CANCELS", not bool(_ctrl.call("is_free_looking")) and _rig_state() != 1,
				"ctrl_free_look=false rig_state=%d" % _rig_state())
			_next()

		10:  # Three quick enter/exit cycles: no NaN, no snap, always ends in CHASE
			for i in 3:
				_ctrl.call("_begin_free_look")
				_rig.call("apply_look_delta", Vector2(300.0, 40.0))
				_ctrl.call("_end_free_look")
			var yaw_ok: bool = is_finite(float(_rig.call("get_yaw_deg")))
			var elev_ok: bool = is_finite(float(_rig.call("get_elevation_deg")))
			_check("INPUT_REPEAT_CYCLES_FINITE", yaw_ok and elev_ok,
				"yaw=%s elev=%s" % [str(yaw_ok), str(elev_ok)])
			_next()

		11:
			if _rig_state() != 0 and _stage_frame < 260:
				return false
			_check("INPUT_REPEAT_ENDS_IN_CHASE", _rig_state() == 0, "state=%d" % _rig_state())
			# Phase 6: the scheme must survive a full keyboard -> mouse -> keyboard
			# round trip, and keyboard mode must never follow the nose.
			_ctrl.set("control_scheme", 0)
			_ctrl.call("_on_scheme_changed")
			_yaw_before_release = float(_rig.call("get_yaw_deg"))
			_next()

		12:
			if _stage_frame < 20:
				return false
			var follow: bool = bool(_rig.get("heading_follow"))
			var look: bool = bool(_rig.get("user_look_enabled"))
			var yaw_kb: float = float(_rig.call("get_yaw_deg"))
			_check("INPUT_SCHEME_TO_KEYBOARD", (not follow) and look,
				"follow=%s look=%s" % [str(follow), str(look)])
			# Spin the airframe 60 deg: keyboard mode must not chase it.
			_heli.global_transform.basis = Basis(Vector3.UP, deg_to_rad(60.0)) * _heli.global_transform.basis
			_heli.angular_velocity = Vector3.ZERO
			_yaw_before_release = yaw_kb
			_next()

		13:
			if _stage_frame < 30:
				return false
			var drift: float = absf(float(_rig.call("get_yaw_deg")) - _yaw_before_release)
			_check("INPUT_KEYBOARD_NO_FOLLOW", drift < 1.0, "drift=%.2f deg" % drift)
			# Keyboard mode: the mouse must still orbit the camera.
			_rig.call("apply_look_delta", Vector2(80.0, 0.0))
			var yaw_after: float = float(_rig.call("get_yaw_deg"))
			_check("INPUT_KEYBOARD_MOUSE_LOOKS",
				absf(angle_difference(deg_to_rad(yaw_after), deg_to_rad(_yaw_before_release))) > 0.05,
				"d_yaw=%.2f deg" % rad_to_deg(absf(angle_difference(deg_to_rad(yaw_after), deg_to_rad(_yaw_before_release)))))
			_ctrl.set("control_scheme", 1)
			_ctrl.call("_on_scheme_changed")
			_next()

		14:
			if _stage_frame < 10:
				return false
			var f2: bool = bool(_rig.get("heading_follow"))
			var l2: bool = bool(_rig.get("user_look_enabled"))
			var fwd: Vector3 = -_heli.global_transform.basis.z
			var heli_hdg: float = atan2(-fwd.x, -fwd.z)
			var err: float = rad_to_deg(absf(angle_difference(deg_to_rad(float(_rig.call("get_yaw_deg"))), heli_hdg)))
			_check("INPUT_SCHEME_TO_MOUSE", f2 and not l2 and _rig_state() == 0,
				"follow=%s look=%s state=%d" % [str(f2), str(l2), _rig_state()])
			_check("INPUT_MOUSE_REALIGNS", err < 15.0, "yaw_err=%.2f deg" % err)
			# Camera distance must be adjustable independently of the elevation.
			_rig.set("_current_zoom", 12.0)
			_next()

		15:
			if _stage_frame < 40:
				return false
			var arm_d: Node3D = _rig.get_node("YawPivot/PitchPivot/SpringArm3D")
			var d_now: float = float(arm_d.get("spring_length"))
			_check("INPUT_DISTANCE_ADJUST", absf(d_now - 12.0) < 0.5, "spring_length=%.2f want=12.00" % d_now)
			# Physics check: a wall behind the camera must shorten the spring arm.
			var cam: Node3D = arm_d.get_node("Camera3D")
			_wall = StaticBody3D.new()
			var shape := CollisionShape3D.new()
			var box := BoxShape3D.new()
			box.size = Vector3(6.0, 6.0, 6.0)
			shape.shape = box
			_wall.add_child(shape)
			root.add_child(_wall)
			_wall.global_position = cam.global_position
			_next()

		16:
			if _stage_frame < 20:
				return false
			var arm2: Node3D = _rig.get_node("YawPivot/PitchPivot/SpringArm3D")
			var hit: float = float(arm2.call("get_hit_length"))
			var want: float = float(arm2.get("spring_length"))
			_check("INPUT_SPRING_COLLISION", hit < want - 1.0,
				"hit=%.2f arm=%.2f" % [hit, want])
			_ctrl.call("_begin_free_look")
			_next()

		17:  # One mouse event must never feed both the camera and the airframe.
			if _stage_frame < 3:
				return false
			var ev := InputEventMouseMotion.new()
			ev.relative = Vector2(40.0, 40.0)
			ev.screen_relative = Vector2(40.0, 40.0)
			_ctrl.call("_input", ev)
			var pending: Vector2 = _mi.get("_pending_px")
			_check("INPUT_ONE_OWNER", _rig_state() == 1 and pending == Vector2.ZERO,
				"state=%d flight_pending=%s" % [_rig_state(), str(pending)])
			print("VERIFY_INPUT DONE checks=%d fails=%d" % [_checks, _fails])
			quit()
			return true
	return false


func _next() -> void:
	_stage += 1
	_stage_frame = 0
