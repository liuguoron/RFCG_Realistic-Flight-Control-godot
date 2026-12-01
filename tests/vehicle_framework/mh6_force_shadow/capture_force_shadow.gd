extends SceneTree

## Phase 2B-02 - capture the three required operating conditions.
##
## Each case flies the unmodified MH-6 with the shadow recorder attached and
## writes two CSVs (one row per contribution, one row per physics frame) into
## res://tests/vehicle_framework/output/. The flight is never touched: the
## recorder only reads what the original code already computed.
##
##   mh6_force_shadow_hover     稳定悬停      no input, 240 frames
##   mh6_force_shadow_attitude  俯仰/滚转操纵   pitch_fwd + roll_right window
##   mh6_force_shadow_forward   稳定前飞      sustained pitch_fwd, 300 frames
##
## Performance: the recorder's own begin..end time is measured with
## `measure_timing` and reported as avg / P95 / max, with the log off and on.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/capture_force_shadow.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const OUT_DIR := "res://tests/vehicle_framework/output"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)

const CASES := [
	{"name": "mh6_force_shadow_hover", "case": "stable hover", "frames": 240, "actions": []},
	{"name": "mh6_force_shadow_attitude", "case": "pitch + roll input", "frames": 240,
		"actions": [[90, "pitch_fwd", true], [120, "pitch_fwd", false],
				[160, "roll_right", true], [200, "roll_right", false]]},
	{"name": "mh6_force_shadow_forward", "case": "sustained forward flight", "frames": 300,
		"actions": [[90, "pitch_fwd", true]]},
]

var _finished: bool = false
var _case: int = 0
var _pass: int = 0
var _frame: int = 0
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder
var _sum_force: Vector3 = Vector3.ZERO
var _sum_torque: Vector3 = Vector3.ZERO
var _max_acc_error: float = 0.0
var _max_speed: float = 0.0
var _max_alt_error: float = 0.0
var _frames: int = 0
var _off_stats: Dictionary = {}
var _on_stats: Dictionary = {}


func _initialize() -> void:
	print("CAPTURE_FORCE_SHADOW godot=%s" % Engine.get_version_info()["string"])


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		_start_case()
		return false
	var spec: Dictionary = CASES[_case]
	_frame += 1
	# Pass 0 measures the recorder cost with no exporter; pass 1 writes the CSV.
	# The SAME input schedule must run in both passes, otherwise the two passes
	# are not comparable (and the logged case would not be the one measured).
	if _frame > 0:
		_apply_actions(spec)
	var frame: MH6ForceShadowFrame = _rec.frame
	if _pass == 1 and frame.tick >= 0:
		_sum_force += frame.force_sum_world
		_sum_torque += frame.torque_sum_world
		_max_acc_error = maxf(_max_acc_error, frame.accumulator_torque_error())
		_max_speed = maxf(_max_speed, _body.linear_velocity.length())
		_max_alt_error = maxf(_max_alt_error, absf(_body.global_transform.origin.y - START_ALT))
		_frames += 1
	if _frame >= int(spec["frames"]):
		_release_actions(spec)
		if _pass == 0:
			_off_stats = _rec.timing_stats()
			_level.free()
			_level = null
			_body = null
			_rec = null
			_pass = 1
			_frame = 0
		else:
			_on_stats = _rec.timing_stats()
			_close_case(spec)
			_level.free()
			_level = null
			_body = null
			_rec = null
			_case += 1
			_pass = 0
			_frame = 0
			if _case >= CASES.size():
				_report()
	return _finished


func _apply_actions(spec: Dictionary) -> void:
	for entry: Array in spec["actions"]:
		if int(entry[0]) == _frame:
			var action: String = entry[1]
			if bool(entry[2]):
				Input.action_press(action)
			else:
				Input.action_release(action)


func _release_actions(spec: Dictionary) -> void:
	for entry: Array in spec["actions"]:
		Input.action_release(String(entry[1]))


func _start_case() -> void:
	var spec: Dictionary = CASES[_case]
	var packed: PackedScene = load(LEVEL) as PackedScene
	_level = packed.instantiate() as Node3D
	root.add_child(_level)
	_body = _level.get_node("MMTHeliBody") as MMTHeliBody
	_body.global_transform = Transform3D(Basis.IDENTITY, START_POS)
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.gravity_scale = 1.0
	_body.can_sleep = false
	_body.sleeping = false
	var ts: MMTTurboshaftComponent = _body.turboshaft
	ts.request_start()
	ts.run_state = MMTTurboshaftComponent.RunState.RUNNING
	ts.current_rpm = ts.target_rpm
	_body.input_mixer.assist_policy = 0
	_body.input_mixer.mouse_uses_direct_collective = false
	_body.input_mixer.vertical_mode = 1
	_body.input_mixer.altitude.target_alt = START_ALT
	_spin_rotor(_body.main_rotor)
	_spin_rotor(_body.tail_rotor)
	_rec = MH6ForceShadowRecorder.new()
	_rec.measure_timing = true
	if _pass == 1:
		var exporter: MH6ForceShadowExporter = MH6ForceShadowExporter.new()
		exporter.open(OUT_DIR, String(spec["name"]), String(spec["case"]), {
			"start_pos": str(START_POS),
			"actions": str(spec["actions"]),
		})
		if not exporter.is_open():
			print("CAPTURE_ERROR exporter=%s" % exporter.last_error)
		_rec.exporter = exporter
	_body.force_shadow = _rec
	_body.main_rotor.force_shadow = _rec
	_body.tail_rotor.force_shadow = _rec


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _close_case(spec: Dictionary) -> void:
	if _rec != null and _rec.exporter != null:
		_rec.exporter.close()
	var n: int = maxi(_frames, 1)
	print("SHADOW_CASE %s frames=%d mean_force=(%.1f, %.1f, %.1f) mean_torque=(%.1f, %.1f, %.1f) max_acc_err=%s max_speed=%.2f max_alt_err=%.2f" % [
		String(spec["name"]), _frames,
		_sum_force.x / n, _sum_force.y / n, _sum_force.z / n,
		_sum_torque.x / n, _sum_torque.y / n, _sum_torque.z / n,
		str(_max_acc_error), _max_speed, _max_alt_error])
	print("SHADOW_PERF %s log_off_avg=%.2fus log_off_p95=%.2fus log_on_avg=%.2fus log_on_p95=%.2fus max_us=%.2f" % [
		String(spec["name"]),
		float(_off_stats.get("avg_us", 0.0)), float(_off_stats.get("p95_us", 0.0)),
		float(_on_stats.get("avg_us", 0.0)), float(_on_stats.get("p95_us", 0.0)),
		float(_on_stats.get("max_us", 0.0))])
	if _rec != null and _rec.exporter != null:
		print("SHADOW_ROWS %s contributions=%d summary=%d" % [
			String(spec["name"]), _rec.exporter.rows_contributions, _rec.exporter.rows_summary])
	_sum_force = Vector3.ZERO
	_sum_torque = Vector3.ZERO
	_max_acc_error = 0.0
	_max_speed = 0.0
	_max_alt_error = 0.0
	_frames = 0


func _report() -> void:
	print("CAPTURE_FORCE_SHADOW DONE cases=%d" % CASES.size())
	_finished = true
	quit(0)
