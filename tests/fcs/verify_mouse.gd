extends SceneTree

## M1/M2 acceptance for Mouse Flight V1 (headless, no real mouse):
## drive the controller's pending mouse pixels and check the FCS flies the
## aircraft to the resulting pitch/heading targets.

const SETTLE := 240

var _frame := 0
var _ctrl: Node = null
var _heli: RigidBody3D = null
var _stage := 0
var _log: Array[String] = []


func _initialize() -> void:
	var lvl: Node = load("res://levels/mh6_little_bird_demo.tscn").instantiate()
	root.add_child(lvl)
	_heli = lvl.get_node_or_null("MMTHeliBody")
	_ctrl = lvl.get_node_or_null("MMTHeliPlayerController")
	if _ctrl == null:
		for n in lvl.find_children("*", "Node", true, false):
			if n.get_script() and n.get_script().get_global_name() == "MMTHeliPlayerController":
				n.set("target_vehicle", _heli)
				_ctrl = n
				break


func _heading() -> float:
	var b: Basis = _heli.global_transform.basis
	return atan2(-b.z.x, -b.z.z)


func _physics_process(_delta: float) -> bool:
	_frame += 1
	if _heli == null or _ctrl == null:
		if _frame > 30: return true
		return false
	if _frame == 1:
		_heli.global_position = Vector3(10.56, 30.0, 16.76)
		# Keep gravity on: the altitude loop then has a real error to work against
		# and the rotor produces thrust. (Gravity off + a zero altitude target
		# leaves collective at 0, so the airframe cannot respond to cyclic at all.)
		_heli.can_sleep = false
		var filt0 = _heli.get("input_mixer")
		filt0.set("_alt_mode", 2)
		var alt0 = filt0.get("altitude")
		if alt0 != null:
			alt0.set("target_alt", 30.0)
			alt0.set("has_target", true)
		var filt = _heli.get("input_mixer")
		filt.set("_alt_mode", 2)
		filt.set("_dbg_target_alt", 30.0)
		return false
	if _frame == 5:
		_ctrl.set("control_scheme", 1)
		_ctrl.call("_on_scheme_changed")
		return false

	if _frame == SETTLE:
		_log.append("settled pitch=%.2f hdg=%.1f" % [rad_to_deg(asin(clampf(-_heli.global_transform.basis.z.y, -1, 1))), rad_to_deg(_heading())])
		# 200 px right -> +16 deg heading target
		_ctrl.get("mouse_input").call("accumulate_pixels", Vector2(200, 0))
		return false
	if _frame == SETTLE + 360:
		var mi = _ctrl.get("mouse_input")
		_log.append("after yaw flick: hdg=%.1f target=%.1f err=%.1f rate=%.2f deg/s" % [
			rad_to_deg(_heading()), rad_to_deg(mi.target_heading_rad),
			rad_to_deg(wrapf(mi.target_heading_rad - MMTCFSHeadingController.heading_of(_heli.global_transform.basis), -PI, PI)),
			rad_to_deg(_heli.angular_velocity.y)])
		# 300 px up -> +18 deg pitch target (nose up)
		mi.call("accumulate_pixels", Vector2(0, -300))
		return false
	if _frame == SETTLE + 720:
		var mi = _ctrl.get("mouse_input")
		var pitch: float = rad_to_deg(asin(clampf(-_heli.global_transform.basis.z.y, -1, 1)))
		_log.append("after pitch flick: pitch=%.1f target=%.1f err=%.1f roll=%.1f hdg=%.1f" % [
			pitch, rad_to_deg(mi.target_pitch_rad), pitch - rad_to_deg(mi.target_pitch_rad),
			rad_to_deg(asin(clampf(_heli.global_transform.basis.x.y, -1, 1))), rad_to_deg(_heading())])
		# A held -> should bank towards -20 deg
		Input.action_press("roll_left")
		return false
	if _frame == SETTLE + 900:
		Input.action_release("roll_left")
		var mi = _ctrl.get("mouse_input")
		_log.append("bank left held: roll=%.1f target=%.1f" % [
			rad_to_deg(asin(clampf(_heli.global_transform.basis.x.y, -1, 1))), rad_to_deg(mi.target_bank_rad)])
		return false
	if _frame == SETTLE + 1140:
		var mi = _ctrl.get("mouse_input")
		_log.append("after release: roll=%.1f target=%.1f" % [
			rad_to_deg(asin(clampf(_heli.global_transform.basis.x.y, -1, 1))), rad_to_deg(mi.target_bank_rad)])
		for line in _log:
			print("RESULT ", line)
		return true
	if _frame > 1500:
		for line in _log:
			print("RESULT ", line)
		return true
	return false

