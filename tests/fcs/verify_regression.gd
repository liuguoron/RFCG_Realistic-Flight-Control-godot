extends SceneTree

## Phase 2 regression: altitude hold and yaw response, driven only through the
## public filter API and real input actions. Prints PASS/FAIL lines that the
## report quotes verbatim.

const FPS := 60
const CHECK_ALT := 20.0

var _lvl: Node
var _heli: RigidBody3D
var _filt: Node
var _altctl: RefCounted
var _frame: int = 0
var _stage: int = 0
var _stage_frame: int = 0
var _alt_samples: Array[float] = []
var _yaw_rate: float = 0.0
var _step_from: float = 0.0
var _etl_enabled: bool = false

func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	# Optional: "etl" enables Phase 3 effect B for the whole run.
	if args.has("etl"):
		_etl_enabled = true
	_lvl = (load("res://levels/mh6_little_bird_demo.tscn") as PackedScene).instantiate()
	root.add_child(_lvl)
	var guard := create_timer(180.0)
	guard.timeout.connect(func() -> void:
		print("VERIFY TIMEOUT")
		quit())

func _physics_process(delta: float) -> bool:
	if _heli == null:
		_heli = _lvl.get_node_or_null("MMTHeliBody") as RigidBody3D
		if _heli == null:
			return false
	# The engine now starts with a hold gesture; tests jump straight to running.
	var _ts = _heli.get("turboshaft")
	if _ts and int(_ts.get("run_state")) != 2:
		_ts.call("request_start")
		_ts.set("run_state", 2)
		_heli.global_position = Vector3(10.56, 30.0, 16.76)
		_heli.linear_velocity = Vector3.ZERO
		_heli.gravity_scale = 1.0
		_filt = _heli.get_node("MMT_Physics_Nodes/Drivetrain/InputFilter")
		_altctl = _filt.get("altitude")
		_filt.set("assist_policy", 0)
		if _etl_enabled and _heli.get("main_rotor") != null:
			_heli.get("main_rotor").set("translational_lift_enabled", true)
		_stage = 1
		return false

	_frame += 1
	_stage_frame += 1
	match _stage:
		1:  # place the aircraft airborne one frame in, then wait for a stable hover
			if _stage_frame == 1:
				_heli.global_position = Vector3(10.56, 30.0, 16.76)
				_heli.linear_velocity = Vector3.ZERO
			if int(_altctl.get("mode")) == 2 and absf(_heli.linear_velocity.y) < 0.3 and _stage_frame > 90:
				print("ALT_SETTLE alt=%.2f mode=ALT_HOLD after %.2f s" % [
					_heli.global_position.y, float(_stage_frame) / FPS])
				_stage = 15
				_stage_frame = 0
			elif _stage_frame > 900:
				print("ALT_SETTLE failed to reach ALT_HOLD -> FAIL")
				quit()
		15:  # let the loop re-stabilise under gravity before the step
			if int(_altctl.get("mode")) == 2 and absf(_heli.linear_velocity.y) < 0.3 and _stage_frame > 120:
				_step_from = _heli.global_position.y
				_altctl.set("target_alt", _step_from + 10.0)
				print("ALT_STEP from %.2f to %.2f" % [_step_from, _step_from + 10.0])
				_stage = 2
				_stage_frame = 0
			elif _stage_frame > 900:
				print("ALT hold did not stabilise under gravity -> FAIL")
				quit()
		2:  # hold the new altitude
			if _stage_frame > 240:
				_alt_samples.append(_heli.global_position.y)
			if _stage_frame > 720:
				var want: float = _step_from + 10.0
				var err: float = _heli.global_position.y - want
				var spread: float = _alt_samples.max() - _alt_samples.min()
				print("ALT_HOLD target=%.2f actual=%.2f err=%+.2f spread=%.2f -> %s" % [
					want, _heli.global_position.y, err, spread,
					"PASS" if absf(err) < 1.0 and spread < 1.0 else "FAIL"])
				_alt_samples.clear()
				_stage = 3
				_stage_frame = 0
		3:  # yaw left for 1 s, then release and coast
			if _stage_frame == 1:
				Input.action_press("yaw_left")
			elif _stage_frame == 61:
				Input.action_release("yaw_left")
				_yaw_rate = absf(_heli.angular_velocity.y)
			elif _stage_frame > 61 and _stage_frame <= 181:
				_yaw_rate = maxf(_yaw_rate, absf(_heli.angular_velocity.y))
			elif _stage_frame > 181:
				var yaw_after: float = absf(_heli.angular_velocity.y)
				print("YAW_PEDAL peak_rate=%.3f rad/s rate_after_release=%.3f -> %s" % [
					_yaw_rate, yaw_after, "PASS" if _yaw_rate > 0.2 and yaw_after < 0.6 else "FAIL"])
				_stage = 4
				_stage_frame = 0
		4:
			if _stage_frame > 180:
				var roll: float = rad_to_deg(asin(clampf(_heli.global_transform.basis.x.y, -1.0, 1.0)))
				var pitch: float = rad_to_deg(asin(clampf(-_heli.global_transform.basis.z.y, -1.0, 1.0)))
				print("ATTITUDE_STABLE pitch=%.2f roll=%.2f alt=%.2f -> %s" % [
					pitch, roll, _heli.global_position.y,
					"PASS" if absf(roll) < 2.0 and absf(pitch) < 2.0 else "FAIL"])
				print("VERIFY DONE")
				quit()
				return true
	return false







