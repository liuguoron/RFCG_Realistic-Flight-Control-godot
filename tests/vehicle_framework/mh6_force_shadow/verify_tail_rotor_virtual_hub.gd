extends SceneTree

## Phase 2B-02 - F3 (tail rotor thrust) and its VIRTUAL application point.
##
## The tail rotor force is applied at a point whose local X/Y are forced onto the
## centre of mass, leaving only the Z lever. That is a DYNAMICS convention, not
## the mesh position: the visual hub is 1.37 m higher and 0.34 m to the side, and
## using it would inject a roll/pitch torque that the real aircraft does not have.
##
##   F3-1  force along the body +/-X, no cyclic tilt, no ETL
##   F3-2  application point == COM + basis * (0, 0, dz), dz measured at runtime
##   F3-3  the point is NOT the visual/real hub (the discriminator)
##   F3-4  torque == lever x force and is a yaw torque
##   F3-5  the real hub would give a materially different torque
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_tail_rotor_virtual_hub.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const SETTLE_FRAMES := 120

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _phase: int = 0
var _finished: bool = false
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder


func _initialize() -> void:
	print("TAIL_HUB godot=%s" % Engine.get_version_info()["string"])


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		_boot()
		return false
	_frame += 1
	if _phase == 0 and _frame >= SETTLE_FRAMES:
		_run_checks()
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


func _run_checks() -> void:
	var frame: MH6ForceShadowFrame = _rec.frame
	var basis: Basis = frame.body_basis
	var com: Vector3 = frame.center_of_mass_world
	var f3: MH6ForceShadowTypes.Record = frame.find(MH6ForceShadowTypes.Source.TAIL_ROTOR_THRUST)
	var f2: MH6ForceShadowTypes.Record = frame.find(MH6ForceShadowTypes.Source.MAIN_ROTOR_REACTION)
	_check("F3_RECORDED", f3 != null, "count=%d" % frame.count)
	if f3 == null:
		return
	_check("F3_VALID", f3.is_valid(), "status=%s note=%s" % [f3.status_name(), f3.note])
	_check("F3_AT_POINT_NOT_COM", not f3.at_center_of_mass,
			"at_com=%s" % f3.at_center_of_mass)

	# F3-1: direction is the body +/-X axis, with no tilt and no ETL.
	var right: Vector3 = basis.x
	var along: float = f3.force_world.normalized().dot(right)
	_check("F3_ALONG_BODY_X", absf(along) > 0.999,
			"|f.right|=%.6f |f|=%.2f N" % [absf(along), f3.force_world.length()])
	_check("F3_MATCHES_ROTOR",
			f3.force_world.is_equal_approx(_body.tail_rotor.lift_force_world),
			"recorded=%.4f rotor=%.4f" % [
				f3.force_world.length(), _body.tail_rotor.lift_force_world.length()])

	# F3-2: application point == COM + basis*(0,0,dz), dz measured now.
	var tail_local: Vector3 = _body.to_local(_body.tail_rotor.global_position)
	var com_local: Vector3 = _body.center_of_mass
	var dz: float = tail_local.z - com_local.z
	var expected_app: Vector3 = com + basis * Vector3(0.0, 0.0, dz)
	_check("F3_APPLICATION_COM_PLUS_DZ", f3.application_position_world.distance_to(expected_app) < 0.01,
			"err=%.6f m dz=%.4f expected=(%.3f, %.3f, %.3f)" % [
				f3.application_position_world.distance_to(expected_app), dz,
				expected_app.x, expected_app.y, expected_app.z])
	var lever: Vector3 = f3.lever_arm(com)
	_check("F3_LEVER_ONLY_Z", absf(lever.x) < 0.01 and absf(lever.y) < 0.01,
			"lever=(%.5f, %.5f, %.5f) len=%.4f" % [lever.x, lever.y, lever.z, lever.length()])
	_check("F3_LEVER_LENGTH", absf(lever.length() - absf(dz)) < 0.01,
			"len=%.4f dz=%.4f" % [lever.length(), dz])

	# F3-3: the discriminator - the mesh/visual hub is somewhere else entirely.
	var real_hub_local: Vector3 = tail_local
	var real_lever: Vector3 = basis * (real_hub_local - com_local)
	var gap: float = f3.application_position_world.distance_to(
			frame.body_origin_world + basis * real_hub_local)
	# The virtual point shares the Z lever and drops the X/Y ones, so the gap IS
	# the visual hub"s X/Y offset (1.41 m for the MH-6).
	_check("F3_NOT_VISUAL_HUB", gap > 1.0 and Vector2(real_lever.x, real_lever.y).length() > 1.0,
			"gap=%.3f m (visual hub offset in X/Y is %.2f m)" % [
				gap, Vector2(real_lever.x, real_lever.y).length()])

	# F3-4: torque == lever x force, and it is a yaw torque.
	var tau: Vector3 = f3.torque_from_force(com)
	var tau_cross: Vector3 = lever.cross(f3.force_world)
	_check("F3_TORQUE_IS_LEVER_CROSS_FORCE", tau.distance_to(tau_cross) < 0.01,
			"tau=(%.2f, %.2f, %.2f) cross=(%.2f, %.2f, %.2f)" % [
				tau.x, tau.y, tau.z, tau_cross.x, tau_cross.y, tau_cross.z])
	var up: Vector3 = basis.y
	var yaw_share: float = absf(tau.dot(up)) / maxf(tau.length(), 0.001)
	_check("F3_TORQUE_IS_YAW", yaw_share > 0.999,
			"|tau.up|/|tau|=%.6f |tau|=%.2f N.m" % [yaw_share, tau.length()])

	# F3-5: the real hub would have injected a large roll/pitch torque.
	var tau_real: Vector3 = real_lever.cross(f3.force_world)
	var extra: Vector3 = tau_real - tau
	_check("F3_REAL_HUB_WOULD_DIFFER", extra.length() > 200.0,
			"extra torque=(%.1f, %.1f, %.1f) |extra|=%.1f N.m" % [
				extra.x, extra.y, extra.z, extra.length()])

	# Yaw trim: F2 (reaction) should be balanced by the F3 lever torque.
	if f2 != null and f2.is_valid():
		var residual: Vector3 = f2.torque_world + tau
		_check("F3_YAW_TRIM_RESIDUAL", residual.length() < 120.0,
				"reaction=%.1f tail=%.1f residual=%.1f N.m" % [
					f2.torque_world.length(), tau.length(), residual.length()])
	_check("F3_FRAME_COMPLETE", frame.is_complete, "missing=%s" % str(frame.missing_sources))


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("TAIL %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("TAIL %s %s -> FAIL" % [name, detail])


func _report() -> void:
	print("TAIL SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_TAIL_VIRTUAL_HUB DONE fails=%d" % _fails)
	_finished = true
	quit(0 if _fails == 0 else 1)
