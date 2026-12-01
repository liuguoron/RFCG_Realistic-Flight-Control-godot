extends SceneTree
## 2.3-C 机械刹车定标台：-- <brake_rad_s2> <fps> <out.csv> [window_s]
## 记录投影后参考轴转速/实际角减速度/刹车扭矩/传动比/统一停止/停止锁定/重新启动。

const R2RPM := 9.54929577
var _h: RigidBody3D
var _m: Node
var _t: Node
var _x: Node
var _ts: Node
var _brk := 6.0
var _win := 30.0
var _out := "bench.csv"
func _num(v: Variant) -> float:
	if v is float or v is int:
		return float(v)
	return 0.0

var _rows := PackedStringArray(["fps,brake,f,t,phase,run_state,clutch,freewheel,spool_rpm,fb_rpm,push_inertia,mI,tI,m_drive,m_aero,m_brake,m_net,t_drive,t_aero,t_brake,t_net,main_rpm,tail_rpm,omega_ref,actual_alpha,spin_pre_m,spin_post_m,spin_pre_t,spin_post_t,ratio,stopped,stop_time"])
var _f := 0
var _t0 := 0.0
var _prev_omega := NAN
var _prev_t := 0.0
var _stop_time := -1.0
var _stopped_at := NAN
var _restart_done := false
var _restart_max_jump := 0.0
var _max_alpha := 0.0
var _t_shut := -1.0
var _t_clutch := -1.0
var _t_brake := -1.0

func _initialize() -> void:
	var a := OS.get_cmdline_user_args()
	_brk = float(a[0]) if a.size() > 0 else 6.0
	var fps := int(a[1]) if a.size() > 1 else 60
	_out = a[2] if a.size() > 2 else "bench.csv"
	_win = float(a[3]) if a.size() > 3 else 30.0
	Engine.physics_ticks_per_second = fps
	Engine.max_fps = 0
	var lvl: Node = (load("res://levels/mh6_little_bird_demo.tscn") as PackedScene).instantiate()
	root.add_child(lvl)
	_h = lvl.get_node("MMTHeliBody")
	_m = _h.get("main_rotor")
	_t = _h.get("tail_rotor")
	_x = _h.get("transmission")
	_ts = _h.get("turboshaft")

func _physics_process(delta: float) -> bool:
	_f += 1
	if _f == 3:
		_h.global_position = Vector3(10.56, 30.0, 16.76)
		_h.linear_velocity = Vector3.ZERO
		_h.angular_velocity = Vector3.ZERO
		_h.gravity_scale = 0.0
		_h.can_sleep = false
		_h.set("brake_max_decel_rad_s2", _brk)
		_ts.set("run_state", 2)
		_ts.set("current_rpm", 6000.0)
		_ts.set("engine_spool_rpm", 6000.0)
		_m.spin_vel = 471.0 / R2RPM
		_t.spin_vel = 1993.0 / R2RPM
		return false
	if _f < 6:
		return false
	if _f == 6:
		_ts.call("request_stop")
		_ts.set("run_state", 3)
		_t_shut = _num(_f) * delta
		return false

	var now_t := _t0 + _num(_f) * delta
	var rpm_main: float = absf(_num(_m.spin_vel)) * R2RPM
	var rpm_tail: float = absf(_num(_t.spin_vel)) * R2RPM
	var omega_ref: float = _num(_m.spin_vel) * _num(_x.get("main_gear_ratio"))
	var alpha: float = 0.0
	if is_finite(_prev_omega) and delta > 0.0:
		alpha = (omega_ref - _prev_omega) / delta
		_max_alpha = maxf(_max_alpha, absf(alpha))
	var clutch: bool = bool(_ts.get("clutch_engaged"))
	if _t_clutch < 0.0 and not clutch:
		_t_clutch = now_t
	if _t_brake < 0.0 and _num(_m.brake_torque) > 0.5:
		_t_brake = now_t
	var stopped: bool = bool(_x.get("rotors_stopped"))
	if stopped and _stop_time < 0.0:
		_stop_time = now_t
		_stopped_at = now_t
	var phase := "coast"
	if _stop_time >= 0.0 and now_t > _stop_time:
		phase = "locked"
	if phase == "locked" and not _restart_done and now_t > _stopped_at + 1.0:
		_ts.call("request_start")
		_restart_done = true
		phase = "restart"
	if _restart_done and phase != "restart":
		phase = "restart"
		if now_t > _stopped_at + 3.0:
			var fs := FileAccess.open(_out, FileAccess.WRITE)
			if fs:
				fs.store_string("\n".join(_rows))
				fs.close()
			print("BENCH brake=%.1f fps=%d t_shut=%.2f t_clutch=%.2f t_brake=%.2f t_stop=%.2f brake_dur=%.2f rpm=%.1f/%.1f" % [
				_brk, Engine.physics_ticks_per_second, _t_shut, _t_clutch, _t_brake, _stop_time,
				(_stop_time - _t_brake), rpm_main, rpm_tail])
			return true
	_rows.append("%d,%.1f,%d,%.3f,%s,%d,%s,%s,%.1f,%.1f,%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.4f,%.3f,%.4f,%.4f,%.4f,%.4f,%.6f,%s,%.2f" % [
		Engine.physics_ticks_per_second, _brk, _f, now_t - 3.0 * delta, phase,
		int(_ts.get("run_state")), str(clutch), str(bool(_h.get("freewheel_disengaged"))),
		_num(_ts.get("engine_spool_rpm")), _num(_ts.get("rotor_feedback_rpm")), _num(_ts.get("push_inertia")),
		_num(_m.get("effective_total_inertia")), _num(_t.get("effective_total_inertia")),
		_num(_m.get("debug_drive_torque")), _num(_m.get("debug_aero_torque")), _num(_m.get("debug_brake_torque")), _num(_m.get("debug_net_torque")),
		_num(_t.get("debug_drive_torque")), _num(_t.get("debug_aero_torque")), _num(_t.get("debug_brake_torque")), _num(_t.get("debug_net_torque")),
		rpm_main, rpm_tail, omega_ref, alpha,
		_num(_m.get("debug_omega_pre")), _num(_m.spin_vel), _num(_t.get("debug_omega_pre")), _num(_t.spin_vel),
		_num(_x.get("debug_ratio_after_projection")), str(stopped), _stop_time])
	_prev_omega = omega_ref
	if now_t > _win:
		var fs2 := FileAccess.open(_out, FileAccess.WRITE)
		if fs2:
			fs2.store_string("\n".join(_rows))
			fs2.close()
		print("BENCH brake=%.1f fps=%d stop_time=%.2f max_alpha=%.2f timeout rpm=%.1f/%.1f" % [
			_brk, Engine.physics_ticks_per_second, _stop_time, _max_alpha, rpm_main, rpm_tail])
		return true
	return false




