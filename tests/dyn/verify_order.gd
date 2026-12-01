extends SceneTree
## 积分顺序验证：投影完成时刻 vs 一帧结束时刻的传动比偏差。

const R2R := 0.10471975511965977
var _h: RigidBody3D
var _m: Node
var _t: Node
var _x: Node
var _f := 0
var _time := 0.0
var _max_ap := 0.0
var _max_te := 0.0
var _max_era := 0.0
var _max_ert := 0.0
var _out := "order.csv"
var _rows := PackedStringArray()

func _initialize() -> void:
	var a := OS.get_cmdline_user_args()
	var fps := int(a[0]) if a.size() > 0 else 60
	_out = a[1] if a.size() > 1 else "order.csv"
	Engine.physics_ticks_per_second = fps
	Engine.max_fps = 0
	var lvl: Node = (load("res://levels/mh6_little_bird_demo.tscn") as PackedScene).instantiate()
	root.add_child(lvl)
	_h = lvl.get_node("MMTHeliBody")
	_m = _h.get("main_rotor")
	_t = _h.get("tail_rotor")
	_x = _h.get("transmission")
	_rows.append("fps,f,t,ratio_after_proj,ratio_tick_end,sync_err_after_proj,sync_err_tick_end")

func _physics_process(delta: float) -> bool:
	_f += 1
	if _f < 3:
		return false
	if _f == 3:
		_h.global_position = Vector3(10.56, 30.0, 16.76)
		_h.linear_velocity = Vector3.ZERO
		_h.angular_velocity = Vector3.ZERO
		_h.gravity_scale = 0.0
		_h.can_sleep = false
		_h.set("brake_max_decel_rad_s2", 6.0)
		var ts = _h.get("turboshaft")
		if ts:
			ts.call("request_stop")
			ts.set("run_state", 0)
			ts.set("current_rpm", 0.0)
			ts.set("engine_spool_rpm", 0.0)
		_m.spin_vel = 471.0 * R2R
		_t.spin_vel = 1993.0 * R2R
		return false
	var gap := absf(float(_x.get("debug_ratio_after_projection")) - 1.0)
	var te := absf(float(_x.get("debug_ratio_tick_end")) - 1.0)
	_max_ap = maxf(_max_ap, gap)
	_max_te = maxf(_max_te, te)
	_max_era = maxf(_max_era, absf(float(_x.get("debug_sync_error_after_projection"))))
	_max_ert = maxf(_max_ert, absf(float(_x.get("debug_sync_error_tick_end"))))
	_time += delta
	_rows.append("%d,%d,%.4f,%.6f,%.6f,%.6f,%.6f" % [Engine.physics_ticks_per_second, _f, _time,
		float(_x.get("debug_ratio_after_projection")), float(_x.get("debug_ratio_tick_end")),
		float(_x.get("debug_sync_error_after_projection")), float(_x.get("debug_sync_error_tick_end"))])
	if _time >= 10.0:
		var fs := FileAccess.open(_out, FileAccess.WRITE)
		if fs:
			fs.store_string("\n".join(_rows))
			fs.close()
		print("ORDER fps=%d max_gap_after_proj=%.6f max_gap_tick_end=%.6f max_err_after_proj=%.6f max_err_tick_end=%.6f" % [
			Engine.physics_ticks_per_second, _max_ap, _max_te, _max_era, _max_ert])
		return true
	return false
