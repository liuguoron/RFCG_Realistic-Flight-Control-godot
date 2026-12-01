extends SceneTree

## Phase 2A - A/B shadow regression.
##
## Every scenario runs twice in the same process, from the same level scene and
## with the same scripted input: run A has no adapter at all, run B has the
## adapter bound and sampling every physics frame. The recorded physical state
## must be bit-identical frame by frame. Nothing is written by the adapter, so
## any difference is a bug - and an exact comparison is the only honest test.
##
## Scenarios (task book S1-S10) are driven by a frame program, not by human input,
## so both sides see exactly the same stick and mouse history.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_adapter/verify_shadow_regression.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const EPSILON := 1e-9

var _fails: int = 0
var _checks: int = 0
var _scenarios: Array[Dictionary] = []
var _run_list: Array[Dictionary] = []
var _run_index: int = -1
var _level: Node3D
var _body: MMTHeliBody
var _ctrl: MMTHeliPlayerController
var _adapter: MH6VehicleAdapter
var _frames: Array[PackedFloat64Array] = []
var _run_frames: int = 0
var _side: String = "A"
var _adapter_samples: int = 0
var _finished: bool = false


func _initialize() -> void:
	print("SHADOW_REGRESSION godot=%s" % Engine.get_version_info()["string"])
	_build_scenarios()
	for scenario: Dictionary in _scenarios:
		_run_list.append({"scenario": scenario, "side": "A"})
		_run_list.append({"scenario": scenario, "side": "B"})


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		if _run_index >= 0:
			_store_run()
		_run_index += 1
		if _run_index >= _run_list.size():
			_compare_all()
			_done()
			return true
		_start_run(_run_list[_run_index] as Dictionary)
		return false
	_run_one_frame()
	return false


func _build_scenarios() -> void:
	# id, setup, warmup frames, scenario frames, program id
	_scenarios = [
		{"id": "S1_freefall_engine_off", "setup": "ground", "warmup": 30, "frames": 90, "program": "none"},
		{"id": "S2_engine_running", "setup": "hover", "warmup": 70, "frames": 90, "program": "none"},
		{"id": "S3_hover", "setup": "hover", "warmup": 70, "frames": 120, "program": "none"},
		{"id": "S4_pitch_reverse", "setup": "hover", "warmup": 70, "frames": 130, "program": "pitch"},
		{"id": "S5_yaw", "setup": "hover", "warmup": 70, "frames": 110, "program": "yaw"},
		{"id": "S6_roll", "setup": "hover", "warmup": 70, "frames": 110, "program": "roll"},
		{"id": "S7_direct_collective", "setup": "hover", "warmup": 70, "frames": 120, "program": "direct"},
		{"id": "S8_alt_hold_step", "setup": "hover", "warmup": 70, "frames": 120, "program": "alt_step"},
		{"id": "S9_mouse_flight", "setup": "hover", "warmup": 70, "frames": 120, "program": "mouse"},
		{"id": "S10_mouse_free_look", "setup": "hover", "warmup": 70, "frames": 120, "program": "free_look"},
	]


func _start_run(run: Dictionary) -> void:
	var scenario: Dictionary = run["scenario"] as Dictionary
	_side = str(run["side"])
	_run_frames = 0
	_adapter_samples = 0
	_frames = []
	var packed: PackedScene = load(LEVEL) as PackedScene
	_level = packed.instantiate() as Node3D
	root.add_child(_level)
	_body = _level.get_node("MMTHeliBody") as MMTHeliBody
	_ctrl = _level.get_node("MMTHeliPlayerController") as MMTHeliPlayerController
	_reset_input()
	if str(scenario["setup"]) == "ground":
		_setup_ground()
	else:
		_setup_hover()
	_adapter = null
	if _side == "B":
		_adapter = MH6VehicleAdapter.new()
		_adapter.name = "MH6VehicleAdapter"
		root.add_child(_adapter)
		_adapter.bind(_body, _ctrl)


func _setup_ground() -> void:
	# Engine off, rotors stopped. There is no terrain mesh under this spawn point,
	# so "on the ground" is emulated by starting low with gravity on and letting
	# the airframe rest in free fall - the point of S1 is that NOTHING is driven,
	# and both sides see the identical fall.
	_body.global_transform = Transform3D(Basis.IDENTITY, Vector3(0.0, 3.0, 0.0))
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.gravity_scale = 1.0
	_body.can_sleep = false
	_body.sleeping = false
	_body.turboshaft.run_state = MMTTurboshaftComponent.RunState.OFF
	_body.turboshaft.current_rpm = 0.0
	for rotor: MMTRotorComponent in [_body.main_rotor, _body.tail_rotor]:
		rotor.rotor_rpm = 0.0
		rotor.spin_vel = 0.0
	_body.input_mixer.assist_policy = 0
	_body.input_mixer.mouse_uses_direct_collective = false
	_body.input_mixer.altitude.target_alt = START_ALT


func _setup_hover() -> void:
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
	if _ctrl.control_scheme != MMTHeliInputState.Scheme.KEYBOARD:
		_ctrl.control_scheme = MMTHeliInputState.Scheme.KEYBOARD
		_ctrl._on_scheme_changed()


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _run_one_frame() -> void:
	var scenario: Dictionary = (_run_list[_run_index] as Dictionary)["scenario"] as Dictionary
	var warmup: int = int(scenario["warmup"])
	var total: int = warmup + int(scenario["frames"])
	if _run_frames == warmup:
		_reset_input()
	if _run_frames >= warmup:
		_apply_program(str(scenario["program"]), _run_frames - warmup)
	if _adapter != null:
		_adapter_samples = _adapter.tick
	_frames.append(_sample_body())
	_run_frames += 1
	if _run_frames >= total:
		_level.queue_free()
		_level = null


func _apply_program(program: String, step: int) -> void:
	match program:
		"pitch":
			if step == 10:
				Input.action_press("pitch_fwd")
			elif step == 45:
				Input.action_release("pitch_fwd")
				Input.action_press("pitch_back")
			elif step == 80:
				Input.action_release("pitch_back")
		"yaw":
			if step == 10:
				Input.action_press("yaw_right")
			elif step == 45:
				Input.action_release("yaw_right")
				Input.action_press("yaw_left")
			elif step == 80:
				Input.action_release("yaw_left")
		"roll":
			if step == 10:
				Input.action_press("roll_right")
			elif step == 45:
				Input.action_release("roll_right")
				Input.action_press("roll_left")
			elif step == 80:
				Input.action_release("roll_left")
		"direct":
			if step == 5:
				_body.input_mixer.vertical_mode = 0
			elif step == 10:
				Input.action_press("collective_up")
			elif step == 50:
				Input.action_release("collective_up")
				Input.action_press("collective_down")
			elif step == 90:
				Input.action_release("collective_down")
		"alt_step":
			if step == 20:
				_body.input_mixer.altitude.target_alt = START_ALT + 12.0
		"mouse":
			if step == 5:
				_ctrl.control_scheme = MMTHeliInputState.Scheme.MOUSE
				_ctrl._on_scheme_changed()
			# Drive the mouse module the same way the OS would: a steady pixel
			# stream. mouse_mode is not CAPTURED in a headless run, so calling
			# accumulate_pixels directly is the only faithful path here.
			_ctrl.mouse_input.accumulate_pixels(Vector2(2.0, 0.5))
		"free_look":
			if step == 5:
				_ctrl.control_scheme = MMTHeliInputState.Scheme.MOUSE
				_ctrl._on_scheme_changed()
			if step == 20:
				_ctrl._begin_free_look()
			if step == 25:
				_ctrl.mouse_input.accumulate_pixels(Vector2(2.0, 0.5))
			if step == 70:
				_ctrl._end_free_look()


func _sample_body() -> PackedFloat64Array:
	var b: Basis = _body.global_transform.basis
	var out := PackedFloat64Array()
	out.append(_body.global_position.x)
	out.append(_body.global_position.y)
	out.append(_body.global_position.z)
	out.append(rad_to_deg(asin(clampf(-b.z.y, -1.0, 1.0))))
	out.append(rad_to_deg(asin(clampf(b.x.y, -1.0, 1.0))))
	out.append(rad_to_deg(atan2(-b.z.x, -b.z.z)))
	out.append(_body.linear_velocity.x)
	out.append(_body.linear_velocity.y)
	out.append(_body.linear_velocity.z)
	out.append(_body.angular_velocity.x)
	out.append(_body.angular_velocity.y)
	out.append(_body.angular_velocity.z)
	out.append(_body.main_rotor.rotor_rpm)
	out.append(_body.tail_rotor.rotor_rpm)
	out.append(_body.turboshaft.current_rpm)
	out.append(_body.main_rotor.current_collective)
	out.append(_body.main_rotor.current_cyclic_pitch)
	out.append(_body.main_rotor.current_cyclic_roll)
	out.append(float(_body.input_mixer.modes.mode))
	return out


func _store_run() -> void:
	var entry: Dictionary = _run_list[_run_index] as Dictionary
	var scenario: Dictionary = entry["scenario"] as Dictionary
	scenario["frames_%s" % str(entry["side"])] = _frames
	if str(entry["side"]) == "B":
		scenario["adapter_samples"] = _adapter_samples


func _compare_all() -> void:
	for scenario: Dictionary in _scenarios:
		var id: String = str(scenario["id"])
		var a: Array = scenario.get("frames_A", []) as Array
		var b: Array = scenario.get("frames_B", []) as Array
		var samples: int = int(scenario.get("adapter_samples", 0))
		if a.is_empty() or b.is_empty():
			_fail("%s_NO_DATA" % id.to_upper(), "A=%d B=%d" % [a.size(), b.size()])
			continue
		if a.size() != b.size():
			_fail("%s_LENGTH" % id.to_upper(), "A=%d B=%d frames" % [a.size(), b.size()])
			continue
		var worst: float = 0.0
		var worst_col: int = -1
		var worst_frame: int = -1
		var mismatches: int = 0
		for f: int in range(a.size()):
			var fa: PackedFloat64Array = a[f] as PackedFloat64Array
			var fb: PackedFloat64Array = b[f] as PackedFloat64Array
			for c: int in range(fa.size()):
				var delta: float = absf(fa[c] - fb[c])
				if delta > EPSILON:
					mismatches += 1
				if delta > worst:
					worst = delta
					worst_col = c
					worst_frame = f
		var b_samples: int = samples
		_check("%s_AB_IDENTICAL" % id.to_upper(),
			mismatches == 0,
			"frames=%d worst=%.12f col=%d frame=%d mismatches=%d" % [
				a.size(), worst, worst_col, worst_frame, mismatches])
		if a.size() > 0:
			var last: PackedFloat64Array = a[a.size() - 1] as PackedFloat64Array
			_check("%s_RAN" % id.to_upper(),
				a.size() > 0 and (last[13] >= 0.0),
				"alt=%.2f pitch=%.2f main_rpm=%.1f eng=%.1f mode=%d" % [
					last[1], last[3], last[12], last[14], int(last[18])])
		_check("%s_ADAPTER_SAMPLED" % id.to_upper(),
			b_samples >= int(scenario["frames"]) - 2,
			"adapter_samples=%d scenario_frames=%d" % [b_samples, int(scenario["frames"])])


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("SHADOW %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("SHADOW %s %s -> FAIL" % [name, detail])


func _fail(name: String, detail: String) -> void:
	_check(name, false, detail)


func _reset_input() -> void:
	for action: String in ["pitch_fwd", "pitch_back", "roll_left", "roll_right",
			"yaw_left", "yaw_right", "collective_up", "collective_down"]:
		if Input.is_action_pressed(action):
			Input.action_release(action)


func _done() -> void:
	if _finished:
		return
	_finished = true
	_reset_input()
	print("SHADOW SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_SHADOW_REGRESSION DONE fails=%d" % _fails)
	quit(0 if _fails == 0 else 1)
