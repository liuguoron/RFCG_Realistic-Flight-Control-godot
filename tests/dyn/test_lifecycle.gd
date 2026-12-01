extends SceneTree
## MH6 启停生命周期：停机 → 锁定 1 s → 启动 → 观察 6 s。
## 用法：-s res://tests/dyn/test_lifecycle.gd -- <brake_rad_s2> <fps> <out.csv>

const R2RPM := 9.54929577
var _h: RigidBody3D
var _m: Node
var _t: Node
var _x: Node
var _ts: Node
var _brk := 10.0
var _out := "lifecycle.csv"
var _rows := PackedStringArray(["f,t,phase,run_state,spool_rpm,fb_rpm,clutch,stopped,drive_tq,main_rpm,tail_rpm,ratio"])
var _f := 0
var _t0 := 0.0
var _stopped_at := -1.0
var _start_sent := -1.0
var _clutch_at := -1.0
var _max_tq := 0.0
var _max_jump := 0.0
var _prev_main := 0.0

func _initialize() -> void:
	var a := OS.get_cmdline_user_args()
	_brk = float(a[0]) if a.size() > 0 else 10.0
	var fps := int(a[1]) if a.size() > 1 else 60
	_out = a[2] if a.size() > 2 else "lifecycle.csv"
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
	var now := float(_f) * delta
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
	if _f < 5:
		return false
	var stopped: bool = bool(_x.get("rotors_stopped"))
	var clutch: bool = bool(_ts.get("clutch_engaged"))
	if _f == 5:
		_ts.call("request_stop")
		_ts.set("run_state", 3)
	if stopped and _stopped_at < 0.0:
		_stopped_at = now
	var phase := "shutdown"
	if _stopped_at >= 0.0:
		phase = "locked"
	if _stopped_at >= 0.0 and now > _stopped_at + 1.0 and _start_sent < 0.0:
		_ts.call("request_start")
		_start_sent = now
		phase = "startup"
	if _start_sent >= 0.0:
		phase = "startup"
		if clutch and _clutch_at < 0.0:
			_clutch_at = now
		_max_tq = maxf(_max_tq, absf(float(_m.get("debug_drive_torque"))))
		var m_now: float = absf(float(_m.spin_vel)) * R2RPM
		_max_jump = maxf(_max_jump, absf(m_now - _prev_main) * R2RPM * 0.0 + absf(m_now - _prev_main))
		_prev_main = m_now
		if now > _start_sent + 6.0:
			var fs := FileAccess.open(_out, FileAccess.WRITE)
			if fs:
				fs.store_string("\n".join(_rows))
				fs.close()
			print("LIFE brake=%.1f fps=%d t_stop=%.2f t_start=%.2f t_clutch=%.2f max_drive_tq=%.1f max_main_step=%.2f final=%.1f/%.1f clutch=%s stopped=%s" % [
				_brk, Engine.physics_ticks_per_second, _stopped_at, _start_sent, _clutch_at,
				_max_tq, _max_jump, absf(float(_m.spin_vel)) * R2RPM, absf(float(_t.spin_vel)) * R2RPM,
				str(clutch), str(stopped)])
			return true
	var rpm_m: float = absf(float(_m.spin_vel)) * R2RPM
	var rpm_t: float = absf(float(_t.spin_vel)) * R2RPM
	_rows.append("%d,%.3f,%s,%d,%.0f,%.0f,%s,%s,%.1f,%.1f,%.1f,%.3f" % [
		_f, now, phase, int(_ts.get("run_state")), float(_ts.get("engine_spool_rpm")),
		float(_ts.get("rotor_feedback_rpm")), str(clutch), str(stopped),
		float(_m.get("debug_drive_torque")), rpm_m, rpm_t,
		rpm_t / maxf(rpm_m, 0.001)])
	if now > 40.0:
		print("LIFE timeout stopped=%s" % str(stopped))
		return true
	return false
