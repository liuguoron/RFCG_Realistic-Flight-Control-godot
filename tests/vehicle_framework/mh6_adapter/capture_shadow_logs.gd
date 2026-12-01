extends SceneTree

## Phase 2A - shadow log capture + adapter cost measurement.
##
## Produces the five CSV artefacts required by the task book
## (tests/vehicle_framework/output/shadow_*.csv) and measures the per-frame
## adapter cost with the log both closed and open. The physics is the untouched
## MH-6 chain: the adapter only reads it.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_adapter/capture_shadow_logs.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const ROWS := 180

var _jobs: Array[Dictionary] = [
	{"file": "shadow_idle.csv", "setup": "ground", "program": "none"},
	{"file": "shadow_hover.csv", "setup": "hover", "program": "none"},
	{"file": "shadow_attitude.csv", "setup": "hover", "program": "pitch"},
	{"file": "shadow_yaw.csv", "setup": "hover", "program": "yaw"},
	{"file": "shadow_direct.csv", "setup": "hover", "program": "direct"},
]
var _job: int = -1
var _level: Node3D
var _body: MMTHeliBody
var _ctrl: MMTHeliPlayerController
var _adapter: MH6VehicleAdapter
var _frame: int = 0
var _warm: int = 70
var _rows: int = 0
var _finished: bool = false
var _timing_off: Dictionary = {}
var _timing_on: Dictionary = {}


func _initialize() -> void:
	print("SHADOW_LOGS godot=%s" % Engine.get_version_info()["string"])
	DirAccess.make_dir_recursive_absolute(ProjectSettings.globalize_path("res://tests/vehicle_framework/output"))


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		_job += 1
		if _job >= _jobs.size():
			_report()
			_done()
			return true
		_start()
		return false
	_frame += 1
	var job: Dictionary = _jobs[_job] as Dictionary
	if _frame == _warm:
		_adapter.close_log()
		_timing_off = _adapter.timing_stats()
		_adapter.reset_timings()
		_adapter.open_log(str(job["file"]))
	if _frame > _warm:
		_apply_program(str(job["program"]), _frame - _warm)
		_rows += 1
	if _frame >= _warm + ROWS:
		_timing_on = _adapter.timing_stats()
		_adapter.close_log()
		_level.queue_free()
		_level = null
		_finish_job()
	return false


func _start() -> void:
	var job: Dictionary = _jobs[_job] as Dictionary
	_frame = 0
	_rows = 0
	var packed: PackedScene = load(LEVEL) as PackedScene
	_level = packed.instantiate() as Node3D
	root.add_child(_level)
	_body = _level.get_node("MMTHeliBody") as MMTHeliBody
	_ctrl = _level.get_node("MMTHeliPlayerController") as MMTHeliPlayerController
	_reset_input()
	if str(job["setup"]) == "ground":
		_body.global_transform = Transform3D(Basis.IDENTITY, Vector3(0.0, 3.0, 0.0))
		_body.linear_velocity = Vector3.ZERO
		_body.angular_velocity = Vector3.ZERO
		_body.gravity_scale = 1.0
		_body.turboshaft.run_state = MMTTurboshaftComponent.RunState.OFF
		_body.turboshaft.current_rpm = 0.0
		for rotor: MMTRotorComponent in [_body.main_rotor, _body.tail_rotor]:
			rotor.rotor_rpm = 0.0
			rotor.spin_vel = 0.0
	else:
		_body.global_transform = Transform3D(Basis.IDENTITY, START_POS)
		_body.linear_velocity = Vector3.ZERO
		_body.angular_velocity = Vector3.ZERO
		_body.gravity_scale = 1.0
		var ts: MMTTurboshaftComponent = _body.turboshaft
		ts.request_start()
		ts.run_state = MMTTurboshaftComponent.RunState.RUNNING
		ts.current_rpm = ts.target_rpm
		_spin_rotor(_body.main_rotor)
		_spin_rotor(_body.tail_rotor)
	_body.can_sleep = false
	_body.sleeping = false
	_body.input_mixer.assist_policy = 0
	_body.input_mixer.mouse_uses_direct_collective = false
	_body.input_mixer.vertical_mode = 1
	_body.input_mixer.altitude.target_alt = START_ALT
	_adapter = MH6VehicleAdapter.new()
	_adapter.name = "MH6VehicleAdapter"
	root.add_child(_adapter)
	_adapter.bind(_body, _ctrl)
	_adapter.log_every_frame = true


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _apply_program(program: String, step: int) -> void:
	match program:
		"pitch":
			if step == 10:
				Input.action_press("pitch_fwd")
			elif step == 50:
				Input.action_release("pitch_fwd")
				Input.action_press("pitch_back")
			elif step == 90:
				Input.action_release("pitch_back")
		"yaw":
			if step == 10:
				Input.action_press("yaw_right")
			elif step == 50:
				Input.action_release("yaw_right")
				Input.action_press("yaw_left")
			elif step == 90:
				Input.action_release("yaw_left")
		"direct":
			if step == 5:
				_body.input_mixer.vertical_mode = 0
			elif step == 10:
				Input.action_press("collective_up")
			elif step == 80:
				Input.action_release("collective_up")


func _finish_job() -> void:
	var job: Dictionary = _jobs[_job] as Dictionary
	print("SHADOW_LOG %s rows=%d log_off_avg=%.2fus log_off_p95=%.2fus log_on_avg=%.2fus log_on_p95=%.2fus" % [
		str(job["file"]), _rows,
		float(_timing_off.get("avg_us", 0.0)), float(_timing_off.get("p95_us", 0.0)),
		float(_timing_on.get("avg_us", 0.0)), float(_timing_on.get("p95_us", 0.0))])
	if _adapter != null:
		_adapter.queue_free()
		_adapter = null


func _report() -> void:
	var dir_path: String = "res://tests/vehicle_framework/output"
	var total: int = 0
	for job: Dictionary in _jobs:
		var path: String = "%s/%s" % [dir_path, str(job["file"])]
		var text: String = FileAccess.get_file_as_string(path)
		var lines: PackedStringArray = text.split("\n", false)
		var data_lines: int = 0
		for line: String in lines:
			if not line.begins_with("#") and not line.is_empty():
				data_lines += 1
		total += data_lines
		print("SHADOW_LOG_FILE %s data_rows=%d bytes=%d -> %s" % [
			str(job["file"]), data_lines, text.length(),
			"PASS" if data_lines >= ROWS - 2 else "FAIL"])
	print("SHADOW_LOG_TOTAL rows=%d files=%d" % [total, _jobs.size()])


func _reset_input() -> void:
	for action: String in ["pitch_fwd", "pitch_back", "roll_left", "roll_right",
			"yaw_left", "yaw_right", "collective_up", "collective_down"]:
		if Input.is_action_pressed(action):
			Input.action_release(action)


func _done() -> void:
	_finished = true
	_reset_input()
	print("CAPTURE_SHADOW_LOGS DONE")
	quit(0)
