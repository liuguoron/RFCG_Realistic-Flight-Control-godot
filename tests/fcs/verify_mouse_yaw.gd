extends SceneTree

## GTA-style check: yaw must follow the hand's velocity. Sweep the mouse right for
## 0.5 s, stop, then sweep left for 0.5 s, and confirm the nose reverses instead of
## finishing the old turn.

var _frame := 0
var _heli: RigidBody3D = null
var _ctrl: Node = null
var _hdg0 := 0.0
var _log: Array[String] = []


func _initialize() -> void:
	var lvl: Node = load("res://levels/mh6_little_bird_demo.tscn").instantiate()
	root.add_child(lvl)
	_heli = lvl.get_node_or_null("MMTHeliBody")
	_ctrl = lvl.get_node_or_null("MMTHeliPlayerController")


func _hdg() -> float:
	var fwd: Vector3 = -_heli.global_transform.basis.z
	return rad_to_deg(atan2(fwd.x, -fwd.z))


func _sample(tag: String) -> void:
	_log.append("%-10s t=%5.2fs hdg=%7.1f yawrate=%6.1f deg/s" % [
		tag, float(_frame) / 60.0, _hdg(), rad_to_deg(_heli.angular_velocity.y)])


func _physics_process(_d: float) -> bool:
	_frame += 1
	if _heli == null or _ctrl == null:
		return _frame > 30
	if _frame == 1:
		_heli.global_position = Vector3(10.56, 30.0, 16.76)
		_heli.can_sleep = false
		var f = _heli.get("input_mixer")
		f.set("_alt_mode", 2)
		var alt = f.get("altitude")
		if alt != null:
			alt.set("target_alt", 30.0)
		return false
	if _frame == 5:
		_ctrl.set("control_scheme", 1)
		_ctrl.call("_on_scheme_changed")
		return false
	if _frame == 240:
		_hdg0 = _hdg()
		_sample("start")
		return false
	# right sweep: 12 px per frame for 30 frames (720 px/s -> ~108 deg/s requested)
	if _frame > 240 and _frame <= 270:
		_ctrl.get("mouse_input").call("accumulate_pixels", Vector2(12, 0))
		return false
	if _frame == 300:
		_sample("right_end")
		return false
	# immediately reverse: left sweep
	if _frame > 300 and _frame <= 330:
		_ctrl.get("mouse_input").call("accumulate_pixels", Vector2(-12, 0))
		return false
	if _frame == 360:
		_sample("left_end")
		return false
	if _frame == 480:
		_sample("settled")
		for s in _log:
			print("YAW ", s)
		print("YAW net from start = %+.1f deg" % wrapf(_hdg() - _hdg0, -180.0, 180.0))
		return true
	return false
