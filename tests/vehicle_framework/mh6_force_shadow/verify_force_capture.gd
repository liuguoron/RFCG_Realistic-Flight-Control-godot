extends SceneTree

## Phase 2B-02 - F1 capture verification.
##
## Proves that the shadow record for the MAIN ROTOR THRUST is the very force the
## original code computed and applied:
##   F1-1  hover: vertical thrust, magnitude against the Golden hover numbers
##   F1-4  displaced + rotated body, non-zero COM offset: the recorded
##         application point and COM are real WORLD positions, not offsets
## Plus the lever/torque geometry and the frame bookkeeping (tick, four sources).
##
## Geometry is checked against the SNAPSHOT stored in the frame
## (body_origin_world + body_basis + center_of_mass_world), never against a
## node's global_transform: a RigidBody3D's node transform is one physics frame
## behind its PhysicsDirectBodyState3D, which silently corrupts such a check.
##
## The recorder is attached from the test only; the aircraft flies itself and
## nothing here writes a force.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_force_capture.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const SETTLE_FRAMES := 120
## Window over which the thrust is averaged. The Golden figure is itself a mean
## over 200 frames, so comparing a single instant is meaningless (a hover still
## oscillates around its trim point).
const WINDOW_FRAMES := 120
const ROT_WAIT_FRAMES := 3

## Golden hover thrust: 11766.5 N, mean over frames 400-599 of hover.csv.
const HOVER_THRUST := 11766.5
const HOVER_THRUST_TOL := 0.03
## |hub - com| for the MH-6: hub (0, 2.64075, -0.73396), COM (0, 0.422, -0.7340).
const HUB_COM_DIST := 2.21875

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _phase: int = 0
var _finished: bool = false
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder
var _thrust_sum: float = 0.0
var _thrust_frames: int = 0
var _vertical_sum: float = 0.0
var _captured: MH6ForceShadowFrame
var _rot_basis: Basis = Basis.IDENTITY
var _rot_age: int = 0

var _checks_run: bool = false


func _initialize() -> void:
	print("FORCE_CAPTURE godot=%s" % Engine.get_version_info()["string"])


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
				_phase = 1
		1:
			_accumulate_window()
			if _thrust_frames >= WINDOW_FRAMES:
				_check_hover()
				_phase = 2
		2:
			_rotate_body()
			_phase = 3
		3:
			_rot_age += 1
			if _rot_age >= ROT_WAIT_FRAMES:
				_check_rotated()
				_report()
	return _finished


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


func _accumulate_window() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	var f1: MH6ForceShadowTypes.Record = frame.find(
			MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST)
	if f1 == null or not f1.is_valid():
		return
	_thrust_sum += f1.force_world.length()
	_vertical_sum += f1.force_world.y
	_thrust_frames += 1
	_captured = frame


func _check_hover() -> void:
	if _captured == null:
		_check("F1_RECORDED", false, "no valid F1 frame in %d frames" % WINDOW_FRAMES)
		return
	var frame: MH6ForceShadowFrame = _captured
	var f1: MH6ForceShadowTypes.Record = frame.find(
			MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST)
	_check("F1_RECORDED", f1 != null and _thrust_frames >= WINDOW_FRAMES - 5,
			"frames=%d/%d" % [_thrust_frames, WINDOW_FRAMES])
	if f1 == null:
		return
	_check("F1_VALID", f1.is_valid(), "status=%s note=%s" % [f1.status_name(), f1.note])
	_check("F1_STAGE", f1.stage == MH6ForceShadowTypes.Stage.ROTOR_STEP,
			"stage=%s" % f1.stage_name())
	_check("F1_AT_ROTOR_NOT_COM", not f1.at_center_of_mass,
			"at_com=%s" % f1.at_center_of_mass)
	_check("F1_MATCHES_ROTOR",
			f1.force_world.is_equal_approx(_body.main_rotor.lift_force_world),
			"recorded=%.4f rotor=%.4f" % [
				f1.force_world.length(), _body.main_rotor.lift_force_world.length()])

	var mean_thrust: float = _thrust_sum / maxf(float(_thrust_frames), 1.0)
	var err: float = absf(mean_thrust - HOVER_THRUST) / HOVER_THRUST
	_check("F1_HOVER_THRUST_MEAN", err <= HOVER_THRUST_TOL,
			"mean=%.1f N golden=%.1f N err=%.2f%% frames=%d" % [
				mean_thrust, HOVER_THRUST, err * 100.0, _thrust_frames])
	var mean_vertical: float = _vertical_sum / maxf(float(_thrust_frames), 1.0)
	_check("F1_HOVER_VERTICAL", mean_vertical > 0.99 * mean_thrust,
			"mean_fy=%.1f mean_|f|=%.1f ratio=%.4f" % [
				mean_vertical, mean_thrust, mean_vertical / maxf(mean_thrust, 0.001)])

	# --- geometry, all from the frame snapshot -----------------------------
	var origin: Vector3 = frame.body_origin_world
	var basis: Basis = frame.body_basis
	var hub_local: Vector3 = _body.to_local(_body.main_rotor.global_position)
	var com_local: Vector3 = _body.center_of_mass
	var app_error: float = f1.application_position_world.distance_to(
			origin + basis * hub_local)
	_check("F1_APPLICATION_IS_HUB", app_error < 0.01,
			"err=%.6f m hub_local=(%.4f, %.4f, %.4f)" % [
				app_error, hub_local.x, hub_local.y, hub_local.z])
	_check("F1_COM_IS_WORLD",
			frame.center_of_mass_world.distance_to(origin + basis * com_local) < 0.01,
			"com=(%.3f, %.3f, %.3f) origin=(%.3f, %.3f, %.3f)" % [
				frame.center_of_mass_world.x, frame.center_of_mass_world.y,
				frame.center_of_mass_world.z, origin.x, origin.y, origin.z])
	# A world position, not the offset: the COM sits ~0.85 m from the body origin.
	var com_offset: float = frame.center_of_mass_world.distance_to(origin)
	_check("F1_COM_NOT_ORIGIN", com_offset > 0.5 and com_offset < 1.5,
			"|com-origin|=%.4f m (offset, not a position, would be <=0.85)" % com_offset)
	var lever: Vector3 = f1.lever_arm(frame.center_of_mass_world)
	var expected_lever: Vector3 = basis * (hub_local - com_local)
	_check("F1_LEVER_IS_ROTATED", lever.distance_to(expected_lever) < 0.01,
			"lever=(%.4f, %.4f, %.4f) len=%.4f expected_len=%.4f" % [
				lever.x, lever.y, lever.z, lever.length(), expected_lever.length()])
	_check("F1_LEVER_LENGTH", absf(lever.length() - HUB_COM_DIST) < 0.01,
			"len=%.4f expected=%.4f" % [lever.length(), HUB_COM_DIST])
	_check("F1_TORQUE_FROM_FORCE",
			f1.torque_from_force(frame.center_of_mass_world).is_equal_approx(
				lever.cross(f1.force_world)),
			"tau=(%.2f, %.2f, %.2f)" % [
				f1.torque_from_force(frame.center_of_mass_world).x,
				f1.torque_from_force(frame.center_of_mass_world).y,
				f1.torque_from_force(frame.center_of_mass_world).z])

	_check("F1_FRAME_COMPLETE", frame.is_complete,
			"missing=%s" % str(frame.missing_sources))
	_check("F1_FOUR_SOURCES", frame.count == 4, "count=%d" % frame.count)
	_check("F1_TICK_MONOTONIC", frame.tick >= 0,
			"tick=%d physics_frames=%d" % [frame.tick, Engine.get_physics_frames()])
	_check("F1_RECORDER_CLEAN",
			_rec.duplicate_rejected == 0 and _rec.last_error == "",
			"dupes=%d error=%s" % [_rec.duplicate_rejected, _rec.last_error])


func _rotate_body() -> void:
	# Rotate in place: same altitude, same altitude target, so the collective
	# loop is not disturbed and F1 keeps being applied (a teleport that changes
	# the altitude error makes the FCS drop the collective to zero for a frame).
	_rot_basis = Basis(Vector3.UP, 0.7) * Basis(Vector3.BACK, 0.25)
	var t: Transform3D = _body.global_transform
	_body.global_transform = Transform3D(_rot_basis, t.origin)
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO


func _check_rotated() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	var f1: MH6ForceShadowTypes.Record = frame.find(
			MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST)
	if f1 == null or not f1.is_valid():
		_check("F1_ROT_RECORDED", false, "status=%s note=%s" % [
				"null" if f1 == null else f1.status_name(),
				"" if f1 == null else f1.note])
		return
	_check("F1_ROT_RECORDED", true,
			"tick=%d force=%.1f N" % [frame.tick, f1.force_world.length()])
	var up: Vector3 = frame.body_basis.y
	_check("F1_ROT_BASIS_CHANGED", up.dot(Vector3.UP) < 0.99,
			"up=(%.3f, %.3f, %.3f) up.y=%.4f" % [up.x, up.y, up.z, up.dot(Vector3.UP)])
	var lever: Vector3 = f1.lever_arm(frame.center_of_mass_world)
	var expected: Vector3 = HUB_COM_DIST * up
	_check("F1_ROT_LEVER_FOLLOWS_BASIS", lever.distance_to(expected) < 0.02,
			"lever=(%.3f, %.3f, %.3f) expected=(%.3f, %.3f, %.3f)" % [
				lever.x, lever.y, lever.z, expected.x, expected.y, expected.z])
	var alignment: float = f1.force_world.normalized().dot(up)
	_check("F1_ROT_FORCE_FOLLOWS_BASIS", alignment > 0.99,
			"force.body_up=%.5f" % alignment)
	var app_error: float = f1.application_position_world.distance_to(
			frame.body_origin_world
			+ frame.body_basis * _body.to_local(_body.main_rotor.global_position))
	_check("F1_ROT_APPLICATION", app_error < 0.05, "err=%.5f m" % app_error)
	print("CAPTURE_ROT basis=(%.3f, %.3f, %.3f) tick=%d" % [
			frame.body_basis.y.x, frame.body_basis.y.y, frame.body_basis.y.z, frame.tick])


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("CAPTURE %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("CAPTURE %s %s -> FAIL" % [name, detail])


func _report() -> void:
	print("CAPTURE SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("CAPTURE_RECORDER frames=%d duplicates=%d skipped=%d" % [
		_rec.frames_captured, _rec.duplicate_rejected, _rec.skipped_records])
	print("VERIFY_FORCE_CAPTURE DONE fails=%d" % _fails)
	_finished = true
	quit(0 if _fails == 0 else 1)
