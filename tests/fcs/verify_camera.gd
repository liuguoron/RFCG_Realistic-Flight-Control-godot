extends SceneTree

## Camera snap check: yaw the airframe away from the view, enable Mouse Flight,
## and confirm the rig ends up directly behind the nose.
##
## Phase 2 rewrite note: the rig no longer holds yaw on itself — the yaw lives on
## its YawPivot child and is read through get_yaw_deg(). Setting _rig.rotation.y
## would silently do nothing, so this test drives the rig's own API instead.

var _frame := 0
var _heli: RigidBody3D = null
var _ctrl: Node = null
var _rig: Node3D = null


func _initialize() -> void:
	var lvl: Node = load("res://levels/mh6_little_bird_demo.tscn").instantiate()
	root.add_child(lvl)
	_heli = lvl.get_node_or_null("MMTHeliBody")
	_ctrl = lvl.get_node_or_null("MMTHeliPlayerController")
	_rig = lvl.get_node_or_null("CameraRig")


func _cam_yaw() -> float:
	return float(_rig.call("get_yaw_deg"))


func _physics_process(_d: float) -> bool:
	_frame += 1
	if _heli == null or _ctrl == null or _rig == null:
		return _frame > 30
	if _frame == 1:
		_heli.global_position = Vector3(10.56, 30.0, 16.76)
		return false
	if _frame == 3:
		# Point the nose 40 degrees off (+X side) while the camera still looks -Z.
		_heli.rotation.y = deg_to_rad(-40.0)
		_rig.call("align_behind", Basis())
		return false
	if _frame == 20:
		var fwd: Vector3 = -_heli.global_transform.basis.z
		print("BEFORE heli_hdg=%.1f cam_yaw=%.1f" % [rad_to_deg(atan2(-fwd.x, -fwd.z)), _cam_yaw()])
		_ctrl.set("control_scheme", 1)
		_ctrl.call("_on_scheme_changed")
		return false
	if _frame == 24:
		var fwd2: Vector3 = -_heli.global_transform.basis.z
		var heli_hdg: float = rad_to_deg(atan2(-fwd2.x, -fwd2.z))
		var cam_fwd: Vector3 = _rig.call("get_view_direction")
		var err: float = rad_to_deg(absf(angle_difference(deg_to_rad(_cam_yaw()), deg_to_rad(heli_hdg))))
		print("AFTER  heli_hdg=%.1f cam_yaw=%.1f follow=%s look=%s off=%.1f" % [
			heli_hdg, _cam_yaw(),
			str(_rig.get("heading_follow")), str(_rig.get("user_look_enabled")),
			rad_to_deg(acos(clampf(fwd2.dot(cam_fwd), -1.0, 1.0)))])
		print("CAMERA_SNAP err=%.2f -> %s" % [err, "PASS" if err < 2.0 else "FAIL"])
		return true
	return _frame > 60
