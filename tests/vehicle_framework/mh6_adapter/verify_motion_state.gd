extends SceneTree

## Phase 2A - MotionState adapter contract test.
##
## Drives a REAL MH-6 body (levels/mh6_little_bird_demo.tscn) through the
## adapter's `sample()` and checks every documented field, including the ones
## that must stay invalid (airspeed, ground contact, AGL without a radar hit).
##
## The tree-dependent part runs on the first physics frame: during
## `_initialize()` the root Window is not yet inside the tree, so
## `global_transform` reads return an identity Transform3D and every global-space
## assertion would silently "pass" against zeros.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_adapter/verify_motion_state.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"

var _fails: int = 0
var _checks: int = 0
var _level: Node3D
var _body: MMTHeliBody
var _ctrl: MMTHeliPlayerController
var _adapter: MH6MotionStateAdapter
var _finished: bool = false


func _initialize() -> void:
	print("MOTION_ADAPTER godot=%s" % Engine.get_version_info()["string"])
	var packed: PackedScene = load(LEVEL) as PackedScene
	if packed == null:
		_fail("MOTION_LEVEL", "cannot load %s" % LEVEL)
		_done()
		return
	_level = packed.instantiate() as Node3D
	root.add_child(_level)


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	_finished = true
	_body = _level.get_node_or_null("MMTHeliBody") as MMTHeliBody
	_ctrl = _level.get_node_or_null("MMTHeliPlayerController") as MMTHeliPlayerController
	if _body == null:
		_fail("MOTION_LEVEL", "no MMTHeliBody in level")
		_done()
		return true
	_check("MOTION_LEVEL", _ctrl != null, "body=%s controller=%s" % [
		_body.get_class(), "yes" if _ctrl != null else "no"])

	_test_field_mapping()
	_test_invalid_fields()
	_test_snapshot_isolation()
	_test_tick()
	_done()
	return true


func _test_field_mapping() -> void:
	_adapter = MH6MotionStateAdapter.new()
	var bound: bool = _adapter.bind(_body)
	_check("MOTION_BIND", bound, "bound=%s" % str(bound))

	var pos := Vector3(100.0, 25.0, -40.0)
	var yaw := Basis(Vector3.UP, deg_to_rad(90.0))
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(12.0))
	var basis: Basis = yaw * tilt
	_body.global_transform = Transform3D(basis, pos)
	_body.linear_velocity = Vector3(3.0, -2.0, 5.0)
	_body.angular_velocity = Vector3(0.10, 0.20, -0.30)

	var s: VehicleMotionState = _adapter.sample(7)
	_check("MOTION_POSITION", s.position.is_equal_approx(pos),
		"got=(%.3f, %.3f, %.3f) want=(%.3f, %.3f, %.3f)" % [
			s.position.x, s.position.y, s.position.z, pos.x, pos.y, pos.z])

	var want_q: Quaternion = basis.get_rotation_quaternion()
	var q_err: float = absf(s.orientation.normalized().dot(want_q.normalized()) - 1.0)
	_check("MOTION_ORIENTATION", q_err < 1e-6,
		"quat_err=%.9f q=(%.4f, %.4f, %.4f, %.4f)" % [
			q_err, s.orientation.w, s.orientation.x, s.orientation.y, s.orientation.z])

	_check("MOTION_LINEAR_VELOCITY", s.linear_velocity.is_equal_approx(Vector3(3.0, -2.0, 5.0)),
		"got=(%.3f, %.3f, %.3f)" % [s.linear_velocity.x, s.linear_velocity.y, s.linear_velocity.z])
	_check("MOTION_ANGULAR_VELOCITY",
		s.angular_velocity.is_equal_approx(Vector3(0.10, 0.20, -0.30)),
		"got=(%.3f, %.3f, %.3f)" % [s.angular_velocity.x, s.angular_velocity.y, s.angular_velocity.z])

	var want_speed: float = Vector3(3.0, -2.0, 5.0).length()
	_check("MOTION_SPEED", absf(s.speed - want_speed) < 1e-5,
		"got=%.5f want=%.5f" % [s.speed, want_speed])
	_check("MOTION_ALTITUDE", absf(s.altitude - 25.0) < 1e-5 and s.altitude_valid,
		"alt=%.3f valid=%s (world Y, not AGL)" % [s.altitude, str(s.altitude_valid)])
	_check("MOTION_VERTICAL_VELOCITY", absf(s.vertical_velocity + 2.0) < 1e-5,
		"vvy=%.3f" % s.vertical_velocity)

	_check("MOTION_STATUS_POSITION",
		_adapter.field_status(&"position") == MH6AdapterTypes.FieldStatus.AVAILABLE,
		"status=%s" % MH6AdapterTypes.status_name(_adapter.field_status(&"position")))
	_check("MOTION_STATUS_SPEED",
		_adapter.field_status(&"speed") == MH6AdapterTypes.FieldStatus.DERIVED,
		"status=%s" % MH6AdapterTypes.status_name(_adapter.field_status(&"speed")))


func _test_invalid_fields() -> void:
	var s: VehicleMotionState = _adapter.sample(8)
	_check("MOTION_AIRSPEED_INVALID", not s.airspeed_valid and absf(s.airspeed) < 1e-9,
		"airspeed=%.3f valid=%s (MH-6 has no air data model)" % [s.airspeed, str(s.airspeed_valid)])
	_check("MOTION_GROUND_CONTACT_UNAVAILABLE",
		not s.ground_contact and _adapter.field_status(&"ground_contact") == MH6AdapterTypes.FieldStatus.UNAVAILABLE,
		"contact=%s status=%s (no airframe contact sensor; not inferred from altitude)" % [
			str(s.ground_contact), MH6AdapterTypes.status_name(_adapter.field_status(&"ground_contact"))])

	# AGL: the altitude controller only reports a height when its downward ray
	# hits something. Without a frame hit the adapter must not invent one.
	var frame: MMTCFSFrame = _body.input_mixer._frame
	frame.radar_hit = false
	_adapter.sample(9)
	_check("MOTION_AGL_NO_HIT", not _adapter.altitude_agl_valid,
		"agl=%.3f valid=%s hit=%s" % [
			_adapter.altitude_agl, str(_adapter.altitude_agl_valid), str(frame.radar_hit)])
	frame.radar_hit = true
	frame.radar_alt = 6.25
	_adapter.sample(10)
	_check("MOTION_AGL_HIT", _adapter.altitude_agl_valid and absf(_adapter.altitude_agl - 6.25) < 1e-5,
		"agl=%.3f valid=%s" % [_adapter.altitude_agl, str(_adapter.altitude_agl_valid)])
	frame.radar_hit = false


func _test_snapshot_isolation() -> void:
	_body.global_transform = Transform3D(Basis.IDENTITY, Vector3(1, 2, 3))
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	var s: VehicleMotionState = _adapter.sample(11)
	var copy: VehicleMotionState = _adapter.copy_state()
	_check("MOTION_COPY_INDEPENDENT", copy != s and copy.position.is_equal_approx(s.position),
		"copy_is_same_object=%s copy_pos=(%.2f, %.2f, %.2f)" % [
			str(copy == s), copy.position.x, copy.position.y, copy.position.z])

	# Mutating the MH-6 body afterwards must not rewrite the snapshot we hold.
	_body.global_position = Vector3(50, 60, 70)
	_check("MOTION_SNAPSHOT_ISOLATED", s.position.is_equal_approx(Vector3(1, 2, 3)),
		"snapshot_pos=(%.2f, %.2f, %.2f) body_pos=(%.2f, %.2f, %.2f)" % [
			s.position.x, s.position.y, s.position.z,
			_body.global_position.x, _body.global_position.y, _body.global_position.z])
	_check("MOTION_COPY_STILL_OLD", copy.position.is_equal_approx(Vector3(1, 2, 3)),
		"copy_pos=(%.2f, %.2f, %.2f)" % [copy.position.x, copy.position.y, copy.position.z])


func _test_tick() -> void:
	# The adapter reuses one snapshot object on purpose, so read the tick before
	# the next sample overwrites it.
	var t_a: int = _adapter.sample(100).tick
	var t_b: int = _adapter.sample(-1).tick
	var t_c: int = _adapter.sample(-1).tick
	_check("MOTION_TICK_EXPLICIT", t_a == 100, "tick=%d" % t_a)
	_check("MOTION_TICK_MONOTONIC", t_b == 101 and t_c == 102,
		"ticks=%d,%d" % [t_b, t_c])


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("MOTION %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("MOTION %s %s -> FAIL" % [name, detail])


func _fail(name: String, detail: String) -> void:
	_checks += 1
	_fails += 1
	print("MOTION %s %s -> FAIL" % [name, detail])


func _done() -> void:
	print("MOTION SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_MOTION_STATE DONE fails=%d" % _fails)
	quit(0 if _fails == 0 else 1)
