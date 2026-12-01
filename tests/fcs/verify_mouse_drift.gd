extends SceneTree

## Does the mouse heading hold while the aircraft is actually flying? Weathervane
## stability pulls the nose into the airflow; the heading loop has to beat it.

var _frame := 0
var _heli: RigidBody3D = null
var _ctrl: Node = null
var _samples: Array[String] = []


func _initialize() -> void:
	var lvl: Node = load("res://levels/mh6_little_bird_demo.tscn").instantiate()
	root.add_child(lvl)
	_heli = lvl.get_node_or_null("MMTHeliBody")
	_ctrl = lvl.get_node_or_null("MMTHeliPlayerController")


func _hdg() -> float:
	var fwd: Vector3 = -_heli.global_transform.basis.z
	return rad_to_deg(atan2(fwd.x, -fwd.z))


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
	if _frame == 300:
		_heli.linear_velocity = -_heli.global_transform.basis.z * 20.0
		_ctrl.get("mouse_input").call("accumulate_pixels", Vector2(200, 0))
		return false
	if _frame > 300 and (_frame - 300) % 120 == 0:
		var mi = _ctrl.get("mouse_input")
		_samples.append("t=%.0fs hdg=%.1f target=%.1f err=%.1f yawrate=%.1f deg/s" % [
			float(_frame - 300) / 60.0, _hdg(), rad_to_deg(mi.target_heading_rad),
			wrapf(rad_to_deg(mi.target_heading_rad) - _hdg(), -180.0, 180.0),
			rad_to_deg(_heli.angular_velocity.y)])
		if _frame >= 300 + 600:
			for s in _samples:
				print("DRIFT ", s)
			return true
	return false
