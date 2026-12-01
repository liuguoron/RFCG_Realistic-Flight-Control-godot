extends SceneTree
## 2.3-A 同步算法验收：A 正常同步 / B 尾桨偏 1% / C 尾桨偏 2% / D 完整停机。
## 用法：-s res://tests/dyn/test_sync.gd -- <case> <fps> <out.csv>
## 全部在发动机基准轴上，转子初始转速按齿轮比给定。

const MAIN_RPM0 := 471.0
const TAIL_RPM0 := 1993.0
const RPM_TO_RAD := 0.10471975511965977
const DURATION_S := 10.0

var _heli: RigidBody3D
var _main: Node
var _tail: Node
var _ts: Node
var _trans: Node
var _case: String = "a"
var _brake: bool = false
var _brake_decel: float = 0.0
var _f: int = 0
var _t: float = 0.0
var _lines: PackedStringArray = PackedStringArray()
var _out: String = "sync.csv"
var _kicked: bool = false
var _peak_sync: float = 0.0
var _peak_tail: float = 0.0
var _reversal: bool = false
var _h0: float = 0.0
var _hmin: float = 1e30
var _hmax: float = -1e30

func _initialize() -> void:
	var a := OS.get_cmdline_user_args()
	_case = a[0] if a.size() > 0 else "a"
	var fps: int = int(a[1]) if a.size() > 1 else 60
	_out = a[2] if a.size() > 2 else "sync.csv"
	Engine.physics_ticks_per_second = fps
	Engine.max_fps = 0
	_brake = _case == "d"
	# 机体本身在停机时也会调用刹车接口：A/B/C 用例必须把它关掉，否则三种工况都会带刹车。
	_brake_decel = 6.0 if _brake else 0.0
	var lvl: Node = (load("res://levels/mh6_little_bird_demo.tscn") as PackedScene).instantiate()
	root.add_child(lvl)
	_heli = lvl.get_node("MMTHeliBody")
	_heli.set("brake_max_decel_rad_s2", _brake_decel)
	_main = _heli.get("main_rotor")
	_tail = _heli.get("tail_rotor")
	_ts = _heli.get("turboshaft")
	_trans = _heli.get("transmission")
	if a.size() > 3:
		_trans.set("sync_gain", float(a[3]))
	if a.size() > 4:
		_trans.set("sync_max_rel_accel_rad_s2", float(a[4]))
	_lines.append("fps,f,t,main_rpm,tail_rpm,ratio,sync_tq,sync_imp,omega_err,brake_tq,H,m_drive,m_aero,m_brake,m_net,m_I,t_drive,t_aero,t_brake,t_net,t_I,p_pre,p_post,dp,dp_ratio,de,e_pre,e_post")

func _physics_process(delta: float) -> bool:
	_f += 1
	if _f < 3:
		return false
	if _f == 3:
		_heli.global_position = Vector3(10.56, 30.0, 16.76)
		_heli.linear_velocity = Vector3.ZERO
		_heli.angular_velocity = Vector3.ZERO
		_heli.gravity_scale = 0.0
		_heli.can_sleep = false
		if _ts:
			_ts.call("request_stop")
			_ts.set("run_state", 0)
			_ts.set("current_rpm", 0.0)
			_ts.set("engine_spool_rpm", 0.0)
		var tail_seed: float = TAIL_RPM0
		if _case == "b":
			tail_seed = TAIL_RPM0 * 1.01
		elif _case == "c":
			tail_seed = TAIL_RPM0 * 1.02
		_main.spin_vel = MAIN_RPM0 * RPM_TO_RAD
		_tail.spin_vel = tail_seed * RPM_TO_RAD
		return false

	var main_rpm: float = absf(float(_main.get("spin_vel"))) / RPM_TO_RAD
	var tail_rpm: float = absf(float(_tail.get("spin_vel"))) / RPM_TO_RAD
	var g_m: float = float(_trans.get("main_gear_ratio"))
	var g_t: float = float(_trans.get("tail_gear_ratio"))
	var h: float = float(_main.get("rotor_inertia")) * float(_main.get("spin_vel")) * g_m \
		+ float(_tail.get("rotor_inertia")) * float(_tail.get("spin_vel")) * g_t
	_hmin = minf(_hmin, h)
	_hmax = maxf(_hmax, h)
	if _f == 4:
		_h0 = h

	if _case == "e" and not _kicked and _t >= 2.0:
		# 外部扰动力矩的等效一次性冲击：给尾桨转速叠加 +2%，看刚性约束能否平滑吸收。
		_kicked = true
		_tail.set("spin_vel", float(_tail.get("spin_vel")) * 1.02)
	if _brake and (main_rpm > 0.05 or tail_rpm > 0.05):
		_trans.call("apply_rotor_brake", 6.0, delta, true)
	elif _brake:
		_trans.call("release_rotor_brake")

	var st: float = absf(float(_trans.get("debug_sync_torque")))
	_peak_sync = maxf(_peak_sync, st)
	_peak_tail = maxf(_peak_tail, tail_rpm)
	if float(_main.get("spin_vel")) < -0.01 or float(_tail.get("spin_vel")) < -0.01:
		_reversal = true

	_t += delta
	_lines.append("%d,%d,%.4f,%.3f,%.3f,%.4f,%.1f,%.2f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f" % [
		Engine.physics_ticks_per_second, _f, _t, main_rpm, tail_rpm,
		tail_rpm / maxf(main_rpm, 0.001), float(_trans.get("debug_sync_torque")),
		float(_trans.get("debug_sync_impulse")), float(_trans.get("debug_sync_omega_err")),
		float(_trans.get("debug_brake_torque")), h,
		float(_main.get("debug_drive_torque")), float(_main.get("debug_aero_torque")),
		float(_main.get("debug_brake_torque")), float(_main.get("debug_net_torque")),
		float(_main.get("debug_total_inertia")),
		float(_tail.get("debug_drive_torque")), float(_tail.get("debug_aero_torque")),
		float(_tail.get("debug_brake_torque")), float(_tail.get("debug_net_torque")),
		float(_tail.get("debug_total_inertia")),
		float(_trans.get("debug_sync_p_pre")), float(_trans.get("debug_sync_p_post")),
		float(_trans.get("debug_sync_delta_p")), float(_trans.get("debug_sync_delta_p_ratio")),
		float(_trans.get("debug_sync_delta_energy")), float(_trans.get("debug_sync_energy_pre")),
		float(_trans.get("debug_sync_energy_post"))])

	if _t >= DURATION_S or (_brake and main_rpm <= 0.0):
		var fs := FileAccess.open(_out, FileAccess.WRITE)
		if fs:
			fs.store_string("\n".join(_lines))
			fs.close()
		var nan_hit: bool = is_nan(main_rpm) or is_nan(tail_rpm)
		print("CASE=%s fps=%d rows=%d main_end=%.2f tail_end=%.2f peak_sync=%.1f peak_tail=%.0f reversal=%s H_drift=%.2f%% nan=%s" % [
			_case, Engine.physics_ticks_per_second, _lines.size() - 1, main_rpm, tail_rpm,
			_peak_sync, _peak_tail, str(_reversal),
			100.0 * (_hmax - _hmin) / maxf(absf(_h0), 1.0), str(nan_hit)])
		return true
	return false





