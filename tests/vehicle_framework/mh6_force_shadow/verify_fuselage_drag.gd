extends SceneTree

## Phase 2B-02 - F4 (fuselage aerodynamic drag).
##
## Drag is applied with `apply_central_force`, i.e. at the centre of mass: it can
## never produce a torque, and the shadow must mark it `at_center_of_mass` so no
## lever arm is invented for it.
##
##   F4-1  below the 0.2 m/s gate nothing is applied (recorded as SKIPPED)
##   F4-2  in forward flight |F| == coeff * v^2 (coeff read from the runtime body,
##         which the level overrides to 1.0, not the script default 0.35)
##   F4-3  the force opposes the air-relative velocity
##   F4-4  central force: no lever, no torque
##
## The wind field is disabled in the level (`wind_enabled = false`), so the wind
## branch is reported as UNVERIFIED rather than silently assumed.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_fuselage_drag.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const SETTLE_FRAMES := 120
const PUSH_FRAMES := 150
const SPEED_GATE := 0.2

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _phase: int = 0
var _finished: bool = false
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder
var _best_speed: float = 0.0
var _best_force: float = 0.0
var _best_frame: MH6ForceShadowFrame
var _best_record: MH6ForceShadowTypes.Record


func _initialize() -> void:
	print("FUSELAGE_DRAG godot=%s" % Engine.get_version_info()["string"])


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		_boot()
		return false
	_frame += 1
	match _phase:
		0:
			if _frame >= SETTLE_FRAMES:
				_check_idle()
				Input.action_press("pitch_fwd")
				_phase = 1
				_phase_frames = 0
		1:
			_collect_forward()
			_phase_frames += 1
			if _phase_frames >= PUSH_FRAMES:
				Input.action_release("pitch_fwd")
				_check_forward()
				_report()
	return _finished


var _phase_frames: int = 0


func _boot() -> void:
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
	_body.force_shadow = _rec
	_body.main_rotor.force_shadow = _rec
	_body.tail_rotor.force_shadow = _rec


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _check_idle() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	var f4: MH6ForceShadowTypes.Record = frame.find(MH6ForceShadowTypes.Source.FUSELAGE_DRAG)
	_check("F4_RECORDED", f4 != null, "count=%d" % frame.count)
	if f4 == null:
		return
	var speed: float = _body.linear_velocity.length()
	_check("F4_GATE_SKIPPED", speed < SPEED_GATE and not f4.is_valid(),
			"speed=%.4f m/s status=%s note=%s" % [speed, f4.status_name(), f4.note])
	_check("F4_COEFF_RUNTIME_VALUE", absf(_body.fuselage_drag_coeff - 1.0) < 0.001,
			"coeff=%.3f (script default 0.35, level override 1.0)" % _body.fuselage_drag_coeff)
	_check("F4_WIND_OFF_AT_LEVEL", not _body.wind_enabled,
			"wind_enabled=%s (wind branch therefore UNVERIFIED)" % str(_body.wind_enabled))


func _collect_forward() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	var f4: MH6ForceShadowTypes.Record = frame.find(MH6ForceShadowTypes.Source.FUSELAGE_DRAG)
	var speed: float = _body.linear_velocity.length()
	if f4 != null and f4.is_valid() and speed > _best_speed:
		_best_speed = speed
		_best_force = f4.force_world.length()
		_best_frame = frame
		_best_record = f4


func _check_forward() -> void:
	if _best_record == null:
		_check("F4_FLIGHT_RECORDED", false, "no valid F4 record in %d frames" % PUSH_FRAMES)
		return
	var frame: MH6ForceShadowFrame = _best_frame
	var f4: MH6ForceShadowTypes.Record = _best_record
	_check("F4_FLIGHT_RECORDED", true,
			"speed=%.3f m/s force=%.2f N" % [_best_speed, _best_force])
	var expected: float = _body.fuselage_drag_coeff * _best_speed * _best_speed
	var err: float = absf(_best_force - expected) / maxf(expected, 0.001)
	_check("F4_MAGNITUDE_IS_COEFF_V2", err < 0.02,
			"|F|=%.3f expected=%.3f (coeff=%.2f v=%.3f) err=%.2f%%" % [
				_best_force, expected, _body.fuselage_drag_coeff, _best_speed, err * 100.0])
	var air_vel: Vector3 = _body.linear_velocity
	var opposite: float = f4.force_world.normalized().dot(-air_vel.normalized())
	_check("F4_OPPOSES_VELOCITY", opposite > 0.999,
			"dot=%.6f" % opposite)
	_check("F4_AT_COM", f4.at_center_of_mass, "at_com=%s" % f4.at_center_of_mass)
	_check("F4_NO_LEVER",
			f4.torque_from_force(frame.center_of_mass_world) == Vector3.ZERO,
			"tau_from_force=(%.4f, %.4f, %.4f)" % [
				f4.torque_from_force(frame.center_of_mass_world).x,
				f4.torque_from_force(frame.center_of_mass_world).y,
				f4.torque_from_force(frame.center_of_mass_world).z])
	_check("F4_NO_PURE_TORQUE", f4.torque_world == Vector3.ZERO,
			"tau=(%.4f, %.4f, %.4f)" % [f4.torque_world.x, f4.torque_world.y, f4.torque_world.z])
	_check("F4_STAGE", f4.stage == MH6ForceShadowTypes.Stage.BODY_AERO_STEP,
			"stage=%s" % f4.stage_name())
	# Phase 2B-02.1: a central force is RECORDED at the COM (not at the body
	# origin), so the exported position must equal the COM exactly and the lever
	# must vanish on its own — not because at_center_of_mass tells readers to
	# ignore a bogus position.
	var com_gap: float = f4.application_position_world.distance_to(frame.center_of_mass_world)
	_check("F4_APPLICATION_IS_COM", com_gap < 1.0e-5,
			"app-com=%.9f m app=(%.6f, %.6f, %.6f) com=(%.6f, %.6f, %.6f)" % [
				com_gap,
				f4.application_position_world.x, f4.application_position_world.y,
				f4.application_position_world.z,
				frame.center_of_mass_world.x, frame.center_of_mass_world.y,
				frame.center_of_mass_world.z])
	_check("F4_APPLICATION_NOT_ORIGIN",
			f4.application_position_world.distance_to(frame.body_origin_world) > 0.1,
			"app-origin=%.6f m (must not silently be the body origin)" % \
					f4.application_position_world.distance_to(frame.body_origin_world))
	var lever: Vector3 = f4.lever_arm(frame.center_of_mass_world)
	_check("F4_LEVER_ZERO", lever.length() < 1.0e-6,
			"lever=(%.9f, %.9f, %.9f) len=%.9f" % [lever.x, lever.y, lever.z, lever.length()])
	print("FUSELAGE_DRAG_WIND branch_unverified wind_enabled=%s gust=%s" % [
		str(_body.wind_enabled), str(_body.wind_gust_enabled)])


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("DRAG %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("DRAG %s %s -> FAIL" % [name, detail])


func _report() -> void:
	print("DRAG SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_FUSELAGE_DRAG DONE fails=%d" % _fails)
	_finished = true
	quit(0 if _fails == 0 else 1)
