extends SceneTree
## 2.3-A 帧率无关性测试：同一初始条件（主 471 rpm / 尾 1993 rpm，发动机 OFF、离合器脱开），
## 只靠变速箱按惯量分配的机械刹车减速。用 `--fixed-fps N` 指定帧率。

const MAIN_RPM0 := 471.0
const TAIL_RPM0 := 1993.0
const RPM_TO_RAD := 0.10471975511965977  # 2*PI/60
const BRAKE_DECEL := 6.0
const DURATION_S := 10.0

var _heli: RigidBody3D
var _main: Node
var _tail: Node
var _ts: Node
var _trans: Node
var _f: int = 0
var _lines: PackedStringArray = PackedStringArray()
var _stopped_at: float = -1.0
var _t: float = 0.0
var _next_mark: int = 1

func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	_out_path = args[0] if args.size() > 0 else "brake_fps.csv"
	var fps: int = int(args[1]) if args.size() > 1 else 60
	Engine.physics_ticks_per_second = fps
	Engine.max_fps = 0
	var lvl: Node = (load("res://levels/mh6_little_bird_demo.tscn") as PackedScene).instantiate()
	root.add_child(lvl)
	_heli = lvl.get_node("MMTHeliBody")
	_main = _heli.get("main_rotor")
	_tail = _heli.get("tail_rotor")
	_ts = _heli.get("turboshaft")
	_trans = _heli.get("transmission")
	_lines.append("fps,f,t,main_rpm,tail_rpm,ratio,brake_tq")
	_physics_process_connect()

func _physics_process_connect() -> void:
	pass

func _physics_process(delta: float) -> bool:
	_f += 1
	if _f < 3:
		return false
	if _f == 3:
		# 冻结初始条件：机头朝上悬停、无初速，发动机已停、离合器脱开。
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
		_main.spin_vel = MAIN_RPM0 * RPM_TO_RAD
		_tail.spin_vel = TAIL_RPM0 * RPM_TO_RAD
		return false

	var main_rpm: float = absf(float(_main.get("spin_vel"))) / RPM_TO_RAD
	var tail_rpm: float = absf(float(_tail.get("spin_vel"))) / RPM_TO_RAD
	var ratio: float = tail_rpm / maxf(main_rpm, 0.001)

	if main_rpm > 0.05 or tail_rpm > 0.05:
		_trans.call("apply_rotor_brake", BRAKE_DECEL, delta, true)
	else:
		if _stopped_at < 0.0:
			_stopped_at = _t
		_trans.call("release_rotor_brake")

	_t += delta
	_lines.append("%d,%d,%.4f,%.3f,%.3f,%.4f,%.1f" % [
		Engine.physics_ticks_per_second, _f, _t, main_rpm, tail_rpm, ratio,
		float(_trans.get("debug_brake_torque"))])

	if _t >= DURATION_S or main_rpm <= 0.0:
		_write(_out_path)
		return true
	return false

var _out_path: String = ""

func out_path_seed() -> String:
	return _out_path

func _write(path: String) -> void:
	var f := FileAccess.open(path, FileAccess.WRITE)
	if f:
		f.store_string("\n".join(_lines))
		f.close()
	print("WROTE rows=%d fps=%d stop_at=%.3f" % [_lines.size() - 1, Engine.physics_ticks_per_second, _stopped_at])


