extends SceneTree

## Phase 2 FCS test harness (tests/fcs only - never referenced by gameplay).
##
##   godot --headless --path <project> --fixed-fps 60 -s res://tests/fcs/run_fcs_test.gd \
##         -- <test> <a> <b> <out.csv>
##
## Tests
##   rate_pitch <amp_rad_s> <hold_s>   step the INNER loop with a pitch rate target
##   rate_roll  <amp_rad_s> <hold_s>   same, roll axis
##   sas_pitch  <disturb_deg> <secs>   SAS attitude hold after a disturbance
##   sas_roll   <disturb_deg> <secs>
##   hover      <speed_m-s> <secs>     HOVER ASSIST velocity loop regression
##   flare      <speed_m-s> <alt_m>    AUTO flare authority regression
##   manual     <stick_s> <secs>       MANUAL freedom (no auto-levelling)
##   switch     <n/a> <secs>           MANUAL <-> auto bumpless transfer trace
##
## Every row is one physics frame; the CSV is the evidence, the HUD is not.

const SETTLE_FRAMES := 300
const FPS := 60.0

var _heli: RigidBody3D
var _filt
var _lvl: Node
var _test: String = ""
var _a: float = 0.0
var _b: float = 0.0
var _out: String = ""
var _file: FileAccess
var _rows: PackedStringArray = PackedStringArray()
var _frame: int = 0
var _phase_frame: int = 0
var _phase: String = "boot"
var _alt: float = 30.0
var _started: bool = false
var _done: bool = false
var _flush_at: int = 0
var _last_basis: Basis
var _gain_override: PackedFloat64Array = PackedFloat64Array()

func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	if args.size() >= 4:
		_test = args[0]
		_a = float(args[1])
		_b = float(args[2])
		_out = args[3]
	else:
		_out = "user://fcs_test.csv"
		_test = "sas_pitch"
		_a = 5.0
		_b = 6.0
	if _test == "flare":
		_alt = _b
	for i in range(4, args.size()):
		_gain_override.append(float(args[i]))
	var scene: PackedScene = load("res://levels/mh6_little_bird_demo.tscn")
	_lvl = scene.instantiate()
	root.add_child(_lvl)

func _physics_process(delta: float) -> bool:
	if _done:
		return false
	if _heli == null:
		_boot()
		return false

	_frame += 1
	if _frame > 1500:
		_done = true
	_phase_frame += 1
	_advance()
	_row(delta)

	if _frame % 30 == 0:
		_flush()
	if _done:
		_finish()
	return false

func _boot() -> void:
	_heli = _lvl.get_node_or_null("MMTHeliBody")
	if _heli == null:
		return
	_filt = _heli.get_node_or_null("MMT_Physics_Nodes/Drivetrain/InputFilter")
	_heli.global_position = Vector3(10.56, _alt, 16.76)
	_heli.linear_velocity = Vector3.ZERO
	_heli.angular_velocity = Vector3.ZERO
	_last_basis = _heli.global_transform.basis
	if _filt:
		_filt.get("altitude").target_alt = _alt
		_apply_gains()
		_filt.set("assist_policy", 1) # SAS to settle first
	_file = FileAccess.open(_out, FileAccess.WRITE)
	if _file:
		_file.store_line(_header())
	_phase = "settle"
	_phase_frame = 0

func _apply_gains() -> void:
	# Optional overrides: kp, kd, ki, filter_hz (both axes) - used for the tuning sweep.
	if _gain_override.size() >= 1:
		_filt.set("rate_kp_pitch", _gain_override[0])
		_filt.set("rate_kp_roll", _gain_override[0])
	if _gain_override.size() >= 2:
		_filt.set("rate_kd_pitch", _gain_override[1])
		_filt.set("rate_kd_roll", _gain_override[1])
	if _gain_override.size() >= 3:
		_filt.set("rate_ki_pitch", _gain_override[2])
		_filt.set("rate_ki_roll", _gain_override[2])
	if _gain_override.size() >= 4:
		_filt.set("rate_filter_hz_pitch", _gain_override[3])
		_filt.set("rate_filter_hz_roll", _gain_override[3])


func _advance() -> void:
	match _test:
		"rate_pitch", "rate_roll":
			if _phase == "settle" and _phase_frame >= SETTLE_FRAMES:
				_filt.test_rate_hook_enabled = true
				_phase = "hold"
				_phase_frame = 0
			elif _phase == "hold" and _phase_frame >= int(_b * FPS):
				_filt.test_rate_target_pitch = 0.0
				_filt.test_rate_target_roll = 0.0
				_phase = "release"
				_phase_frame = 0
			elif _phase == "release" and _phase_frame >= int(4.0 * FPS):
				_done = true
			else:
				if _phase == "hold":
					if _test == "rate_pitch":
						_filt.test_rate_target_pitch = _a
					else:
						_filt.test_rate_target_roll = _a
		"sas_pitch", "sas_roll":
			if _phase == "settle" and _phase_frame >= SETTLE_FRAMES:
				_inject_disturbance()
				_phase = "observe"
				_phase_frame = 0
			elif _phase == "observe" and _phase_frame >= int(_b * FPS):
				_done = true
		"hover":
			if _phase == "settle" and _phase_frame >= SETTLE_FRAMES:
				_filt.set("assist_policy", 2)
				_set_forward_speed(_a)
				_phase = "release"
				_phase_frame = 0
			elif _phase == "release":
				Input.action_release("pitch_fwd")
				if _phase_frame >= int(_b * FPS):
					_done = true
		"flare":
			if _phase == "settle" and _phase_frame >= SETTLE_FRAMES:
				if _heli.global_position.y < 10.0:
					_heli.global_position.y = _b
				_set_forward_speed(_a)
				# Optional 3rd argument: assist policy to select (default AUTO).
				var pol: int = 0
				if _gain_override.size() >= 5:
					pol = int(_gain_override[4])
				_filt.set("assist_policy", pol)
				_phase = "release"
				_phase_frame = 0
			elif _phase == "release" and _phase_frame >= int(5.0 * FPS):
				_done = true
		"manual":
			if _phase == "settle" and _phase_frame >= SETTLE_FRAMES:
				_filt.set("assist_policy", 4)
				Input.action_press("pitch_fwd")
				_phase = "pull"
				_phase_frame = 0
			elif _phase == "pull":
				if _phase_frame >= int(_a * FPS):
					_phase = "release"
					_phase_frame = 0
			elif _phase == "release":
				Input.action_release("pitch_fwd")
				if _phase_frame >= int(_b * FPS):
					_done = true
		"switch":
			if _phase == "settle" and _phase_frame >= SETTLE_FRAMES:
				_filt.set("assist_policy", 0)
				Input.action_press("roll_right")
				_phase = "manual"
				_phase_frame = 0
			elif _phase == "manual":
				if _phase_frame >= 45:
					Input.action_release("roll_right")
					_phase = "auto"
					_phase_frame = 0
			elif _phase == "auto":
				if _phase_frame >= 120:
					_filt.set("assist_policy", 4)
					_phase = "manual2"
					_phase_frame = 0
			elif _phase == "manual2":
				if _phase_frame >= 90:
					_done = true

func _inject_disturbance() -> void:
	var b: Basis = _heli.global_transform.basis
	var axis: Vector3 = Vector3.RIGHT if _test == "sas_pitch" else Vector3.BACK
	var rot: Basis = Basis(axis.normalized(), deg_to_rad(_a))
	_heli.global_transform.basis = (b * rot).orthonormalized()
	_heli.angular_velocity = Vector3.ZERO
	_heli.linear_velocity = Vector3.ZERO
	if _filt:
		var mm = _filt.get("modes")
		mm.hold_pitch = 0.0
		mm.hold_roll = 0.0

func _set_forward_speed(speed: float) -> void:
	var fwd: Vector3 = -_heli.global_transform.basis.z
	_heli.linear_velocity = fwd * speed + Vector3.UP * _heli.linear_velocity.y

func _row(dt: float) -> void:
	if _file == null:
		return
	var pitch: float = rad_to_deg(asin(clampf(-_heli.global_transform.basis.z.y, -1.0, 1.0)))
	var roll: float = rad_to_deg(asin(clampf(_heli.global_transform.basis.x.y, -1.0, 1.0)))
	var m: Dictionary = _filt.get_debug_info() if _filt else {}
	var rd: Dictionary = {}
	var rotor = _heli.get("main_rotor")
	if rotor and rotor.has_method("get_debug_info"):
		rd = rotor.get_debug_info()
	var cells: PackedStringArray = PackedStringArray()
	cells.append(str(_frame))
	cells.append("%.3f" % (_frame / FPS))
	cells.append(_phase)
	cells.append(str(m.get("dbg_mode", "")))
	cells.append(str(m.get("dbg_policy", "")))
	cells.append("%.5f" % dt)
	cells.append("%.3f" % _heli.global_position.y)
	cells.append("%.3f" % _heli.linear_velocity.x)
	cells.append("%.3f" % _heli.linear_velocity.z)
	cells.append("%.4f" % float(m.get("dbg_cyclic_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_cyclic_roll", 0.0)))
	cells.append("%.4f" % _heli.angular_velocity.x)
	cells.append("%.4f" % _heli.angular_velocity.z)
	cells.append("%.4f" % float(m.get("dbg_filt_rate_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_filt_rate_roll", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_raw_rate_target_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_raw_rate_target_roll", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_rate_cmd_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_rate_cmd_roll", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_p_term_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_p_term_roll", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_i_term_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_i_term_roll", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_d_term_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_d_term_roll", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_ff_term_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_ff_term_roll", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_total_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_total_roll", 0.0)))
	cells.append("1" if bool(m.get("dbg_sat_pitch", false)) else "0")
	cells.append("1" if bool(m.get("dbg_sat_roll", false)) else "0")
	cells.append("%.4f" % float(m.get("dbg_demand_pitch", 0.0)))
	cells.append("%.4f" % float(m.get("dbg_demand_roll", 0.0)))
	cells.append("%.3f" % pitch)
	cells.append("%.3f" % roll)
	cells.append("%.3f" % rad_to_deg(float(rd.get("tilt_x", 0.0))))
	cells.append("%.3f" % rad_to_deg(float(rd.get("tilt_z", 0.0))))
	cells.append("%.3f" % float(rd.get("rotor_rpm", 0.0)))
	cells.append("%.3f" % float(m.get("dbg_target_alt", 0.0)))
	cells.append("%.3f" % float(m.get("dbg_radar_alt", 0.0)))
	cells.append("1" if bool(m.get("dbg_flare", false)) else "0")
	_rows.append(",".join(cells))

func _header() -> String:
	return "frame,t,phase,mode,policy,dt,alt,vel_x,vel_z,cyc_p,cyc_r,rate_x,rate_z,filt_x,filt_z,raw_tgt_p,raw_tgt_r,cmd_p,cmd_r,p_p,p_r,i_p,i_r,d_p,d_r,ff_p,ff_r,tot_p,tot_r,sat_p,sat_r,demand_p,demand_r,pitch_deg,roll_deg,tilt_cmd_p,tilt_cmd_r,rpm,tgt_alt,radar_alt,flare"

func _flush() -> void:
	if _file == null:
		return
	if _rows.size() == 0:
		return
	for r in _rows:
		_file.store_line(r)
	_rows.clear()
	_file.flush()

func _finish() -> void:
	if _file:
		if _file.get_position() == 0:
			_file.store_line(_header())
		_flush()
		_file.close()
	print("FCS_TEST_DONE %s rows=%d -> %s" % [_test, _frame, _out])
	quit()




