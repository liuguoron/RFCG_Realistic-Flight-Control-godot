extends SceneTree
var _lvl: Node
var _heli: RigidBody3D
var _tr: Node
var _f := 0
var _stop_at := -1
var _lines: PackedStringArray = []
func _initialize() -> void:
	_lvl = load("res://levels/mh6_little_bird_demo.tscn").instantiate()
	root.add_child(_lvl)
func _physics_process(d: float) -> bool:
	_f += 1
	if _heli == null:
		_heli = _lvl.get_node("MMTHeliBody")
		_tr = _heli.get("transmission")
		_heli.gravity_scale = 0.0
		_lines.append("f,t,state,rpm,cmd,main_rpm,tail_rpm,main_tq,tail_tq,sync_tq,brake")
		return false
	var ts = _heli.get("turboshaft")
	if _f == 2:
		ts.call("request_start")
	if _f == 420:
		ts.call("request_stop")
		_stop_at = _f
	if _stop_at > 0 and (is_nan(_heli.main_rotor.rotor_rpm) or is_nan(ts.current_rpm)):
		print("NAN at f=%d state=%s rpm=%.1f main=%.1f tail=%.1f mtq=%.1f sync=%.1f clutch=%s" % [
			_f - _stop_at, ts.get_run_state_name(), ts.current_rpm, _heli.main_rotor.rotor_rpm,
			_heli.tail_rotor.rotor_rpm, _heli.main_rotor.drive_torque, _tr.get("debug_sync_torque"), str(ts.clutch_engaged)])
		quit()
	if _stop_at > 0:
		var t := float(_f - _stop_at) / 60.0
		_lines.append("%d,%.3f,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%s" % [
			_f - _stop_at, t, ts.get_run_state_name(), ts.current_rpm, ts.get("_rpm_command"),
			_heli.main_rotor.rotor_rpm, _heli.tail_rotor.rotor_rpm,
			_heli.main_rotor.drive_torque, _heli.tail_rotor.drive_torque,
			_tr.get("debug_sync_torque"), str(_tr.get("debug_brake_torque"))])
		if t > 8.0 or (_heli.main_rotor.rotor_rpm < 1.0 and t > 1.0):
			var out_dir := "res://tests/vehicle_framework/output"
			DirAccess.make_dir_recursive_absolute(ProjectSettings.globalize_path(out_dir))
			var f := FileAccess.open(out_dir.path_join("shutdown_stage1.csv"), FileAccess.WRITE)
			f.store_string("\n".join(_lines))
			f.close()
			print("WROTE rows=%d final_main=%.1f final_tail=%.1f t=%.2f" % [_lines.size(), _heli.main_rotor.rotor_rpm, _heli.tail_rotor.rotor_rpm, t])
			quit()
	return false



