extends SceneTree

## Phase 3 dynamics scaffold (effects A and B).
##
##   -s res://tests/dyn/run_dyn_test.gd -- <case> <effect:0|1> <out.csv> [param] [param2]
##
## Cases
##   hover      : hold the hover collective for 6 s (steady-state check)
##   step_up    : hover trim -> 0.80 -> hover trim
##   step_down  : hover trim -> 0.45 -> hover trim
##   sweep      : hover trim, forced horizontal airspeed 0..15 m/s (effect B)
##   wind       : hover trim, ground speed 8 m/s forward, wind 8 m/s from the
##                direction given by param2 (0=+X, 90=+Z); effect B on/off
##
## <effect> drives effect A (inflow_enabled) for hover/step_* and effect B
## (translational_lift_enabled) for sweep/wind.
##
## The collective is forced *after* the flight controller has written it, so the
## plant is driven by a known signal while the drivetrain (RPM) keeps running.

const SETTLE_FRAMES := 600
const FPS := 60
const HOVER_COLLECTIVE := 0.658
const SWEEP_SPEEDS := [0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 15.0]
const SWEEP_PLATEAU_FRAMES := 90
const WIND_SPEED := 8.0

var _case := "hover"
var _effect := false
var _csv_path := ""
var _param := 0.18
var _param2 := 0.0
var _out: FileAccess
var _frame := 0
var _heli: RigidBody3D
var _main: MMTRotorComponent
var _filt: Node
var _booted := false
var _rows: PackedStringArray = []

func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	if args.size() >= 3:
		_case = String(args[0])
		_effect = String(args[1]) == "1"
		_csv_path = String(args[2])
	if args.size() >= 4:
		_param = float(args[3])
	if args.size() >= 5:
		_param2 = float(args[4])
	Engine.max_physics_steps_per_frame = 8
	Engine.physics_ticks_per_second = FPS

func _boot() -> void:
	var lvl: Node = load("res://levels/mh6_little_bird_demo.tscn").instantiate()
	root.add_child(lvl)
	_heli = lvl.get_node("MMTHeliBody")
	_main = _heli.get("main_rotor")
	_filt = _heli.get("input_mixer")
	_heli.global_position = Vector3(10.56, 30.0, 16.76)
	_heli.gravity_scale = 1.0
	var alt = _filt.get("altitude")
	if alt != null:
		alt.set("target_alt", 30.0)
	_filt.set("assist_policy", 0)
	_main.set("inflow_enabled", _effect and not _is_etl_case())
	_main.set("inflow_time_constant_s", _param)
	_main.set("translational_lift_enabled", _effect and (_is_etl_case() or _case == "cruise"))
	if _case == "wind":
		_heli.set("wind_enabled", true)
		_heli.set("wind_base_speed_mps", WIND_SPEED)
		_heli.set("wind_direction_deg", _param2)
	_out = FileAccess.open(_csv_path, FileAccess.WRITE)
	_rows.append("frame,t,case,phase,speed,wind_deg,col_rotor,rpm,thrust,alt,vy,eff,vi,axial,etl,inplane,rel_x,rel_z")
	_booted = true

func _is_etl_case() -> bool:
	return _case == "sweep" or _case == "wind"

func _physics_process(_delta: float) -> bool:
	if not _booted:
		_boot()
		return false

	_frame += 1
	if _frame < SETTLE_FRAMES:
		return false
	if _frame == SETTLE_FRAMES and _case != "cruise":
		_heli.set("input_mixer", null)

	var f := _frame - SETTLE_FRAMES
	var t := float(f) / float(FPS)
	if _case == "cruise":
		# Real flight: hold forward cyclic and let the FCS accelerate to cruise.
		if t < 9.0:
			Input.action_press("pitch_fwd")
		else:
			Input.action_release("pitch_fwd")
	var speed := _speed_for_case(t)
	if _is_etl_case():
		# Kinematic longitudinal drive: the rotor sees this airspeed exactly.
		_heli.linear_velocity = Vector3(0.0, 0.0, -speed)
		_heli.angular_velocity = Vector3.ZERO
		_heli.global_position.y = 30.0

	var col := _collective_for_case(t)
	if _case != "cruise":
		_main.current_collective = col

	var dbg: Dictionary = _main.get_debug_info()
	var thrust: float = float(dbg.get("lift_n", 0.0))
	var rel: Vector3 = _heli.linear_velocity

	_rows.append("%d,%.4f,%s,%s,%.2f,%.1f,%.4f,%.2f,%.2f,%.4f,%.4f,%.5f,%.4f,%.4f,%.5f,%.4f,%.4f,%.4f" % [
		f, t, _case, _phase_for_case(t), speed, _param2,
		float(_main.current_collective), float(dbg.get("rpm", 0.0)), thrust,
		_heli.global_position.y, _heli.linear_velocity.y,
		float(dbg.get("inflow_eff", 1.0)),
		float(dbg.get("inflow_vi", 0.0)),
		float(dbg.get("axial_flow", 0.0)),
		float(dbg.get("etl_factor", 1.0)),
		float(dbg.get("etl_inplane", 0.0)),
		rel.x, rel.z,
	])
	if f % 30 == 0:
		_flush()
	if f >= _duration_frames():
		_flush()
		_out.close()
		print("DYN DONE case=%s effect=%s rows=%d" % [_case, str(_effect), _rows.size()])
		quit()
		return true
	return false

func _duration_frames() -> int:
	if _case == "cruise":
		return 900
	if _case == "sweep":
		return SWEEP_SPEEDS.size() * SWEEP_PLATEAU_FRAMES
	return 360

func _speed_for_case(t: float) -> float:
	if _case == "sweep":
		var idx: int = clampi(int(t * FPS / SWEEP_PLATEAU_FRAMES), 0, SWEEP_SPEEDS.size() - 1)
		return float(SWEEP_SPEEDS[idx])
	if _case == "wind":
		return WIND_SPEED
	return 0.0

func _collective_for_case(t: float) -> float:
	match _case:
		"step_up":
			if t >= 2.0 and t < 3.5:
				return 0.80
			return HOVER_COLLECTIVE
		"step_down":
			if t >= 2.0 and t < 3.5:
				return 0.45
			return HOVER_COLLECTIVE
		_:
			return HOVER_COLLECTIVE

func _phase_for_case(t: float) -> String:
	if _case == "hover":
		return "hold"
	if _case == "sweep":
		var idx: int = clampi(int(t * FPS / SWEEP_PLATEAU_FRAMES), 0, SWEEP_SPEEDS.size() - 1)
		return "v%02d" % int(SWEEP_SPEEDS[idx])
	if _case == "wind":
		return "wind"
	if t < 2.0:
		return "pre"
	if t < 3.5:
		return "step"
	return "post"

func _flush() -> void:
	if _out == null:
		return
	_out.seek(0)
	_out.store_string("\n".join(_rows))
	_out.flush()
