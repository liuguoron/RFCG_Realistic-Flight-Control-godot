extends SceneTree

## Phase 2B-02 - A/B regression: the shadow recorder must not change the flight.
##
## The same scenario is flown twice in one process: pass A with no recorder
## attached, pass B with the recorder attached and exporting nothing. Every
## physics frame is compared: position, orientation, linear/angular velocity,
## rotor and engine RPM, collective, cyclic pitch/roll and the flight mode.
##
## A difference here would mean the instrumentation is not read-only, which is
## the single most important claim of this phase.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_force_shadow_regression.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const ACTION_FRAME := 90
const TOTAL_FRAMES := 150
const EPSILON := 1e-6

const SCENARIOS := [
	{"name": "hover", "action": "", "frames": TOTAL_FRAMES},
	{"name": "pitch", "action": "pitch_fwd", "frames": TOTAL_FRAMES},
	{"name": "yaw", "action": "yaw_right", "frames": TOTAL_FRAMES},
	{"name": "collective", "action": "collective_up", "frames": TOTAL_FRAMES},
]

var _checks: int = 0
var _fails: int = 0
var _finished: bool = false
var _scenario: int = 0
var _pass: int = 0
var _frame_in_pass: int = 0
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder
var _samples_a: Array = []
var _samples_b: Array = []
var _worst: float = 0.0
var _rec_frames_b: int = 0
var _rec_dupes_b: int = 0


func _initialize() -> void:
	print("SHADOW_REGRESSION godot=%s" % Engine.get_version_info()["string"])


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		_start_pass()
		return false
	var spec: Dictionary = SCENARIOS[_scenario]
	_frame_in_pass += 1
	if _frame_in_pass == ACTION_FRAME:
		var action: String = spec["action"]
		if action != "":
			Input.action_press(action)
	var sample: Array = _capture()
	if _pass == 0:
		_samples_a.append(sample)
	else:
		_samples_b.append(sample)
	if _frame_in_pass >= int(spec["frames"]):
		var action2: String = spec["action"]
		if action2 != "":
			Input.action_release(action2)
		if _rec != null:
			_rec_frames_b = _rec.frames_captured
			_rec_dupes_b = _rec.duplicate_rejected
		_level.free()
		_level = null
		_body = null
		_rec = null
		if _pass == 0:
			_pass = 1
			_frame_in_pass = 0
		else:
			_compare()
			_scenario += 1
			_pass = 0
			_frame_in_pass = 0
			_samples_a = []
			_samples_b = []
			if _scenario >= SCENARIOS.size():
				_report()
	return _finished


func _start_pass() -> void:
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
	if _pass == 1:
		_rec = MH6ForceShadowRecorder.new()
		_body.force_shadow = _rec
		_body.main_rotor.force_shadow = _rec
		_body.tail_rotor.force_shadow = _rec


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _capture() -> Array:
	var q: Quaternion = _body.global_transform.basis.get_rotation_quaternion()
	var p: Vector3 = _body.global_transform.origin
	var v: Vector3 = _body.linear_velocity
	var w: Vector3 = _body.angular_velocity
	return [
		p.x, p.y, p.z,
		q.x, q.y, q.z, q.w,
		v.x, v.y, v.z,
		w.x, w.y, w.z,
		_body.main_rotor.rotor_rpm,
		_body.tail_rotor.rotor_rpm,
		_body.turboshaft.current_rpm,
		_body.main_rotor.current_collective,
		_body.main_rotor.current_cyclic_pitch,
		_body.main_rotor.current_cyclic_roll,
		float(_body.input_mixer.modes.mode),
	]


func _compare() -> void:
	var name: String = SCENARIOS[_scenario]["name"]
	var n: int = mini(_samples_a.size(), _samples_b.size())
	var mismatches: int = 0
	var worst: float = 0.0
	var worst_index: int = -1
	for f: int in n:
		var a: Array = _samples_a[f]
		var b: Array = _samples_b[f]
		for i: int in a.size():
			var d: float = absf(float(a[i]) - float(b[i]))
			if d > worst:
				worst = d
				worst_index = i
			if d > EPSILON:
				mismatches += 1
	_worst = maxf(_worst, worst)
	var label: String = "S_%s" % name.to_upper()
	_check("%s_RAN_BOTH" % label, n == int(SCENARIOS[_scenario]["frames"]),
			"frames=%d expected=%d" % [n, int(SCENARIOS[_scenario]["frames"])])
	_check("%s_IDENTICAL" % label, mismatches == 0,
			"worst=%.12f at col %d mismatches=%d eps=%s" % [worst, worst_index,
				mismatches, str(EPSILON)])
	_check("%s_RECORDER_SAMPLED" % label, _rec_frames_b >= int(SCENARIOS[_scenario]["frames"]) - 1,
			"frames_captured=%d dupes=%d" % [_rec_frames_b, _rec_dupes_b])


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("REGRESSION %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("REGRESSION %s %s -> FAIL" % [name, detail])


func _report() -> void:
	print("REGRESSION SUMMARY checks=%d fails=%d worst_overall=%.12f" % [
		_checks, _fails, _worst])
	print("VERIFY_FORCE_SHADOW_REGRESSION DONE fails=%d" % _fails)
	_finished = true
	quit(0 if _fails == 0 else 1)
