extends SceneTree

## Phase 2A acceptance patch - sampling ORDER, frame pairing, angular frame,
## and ground-contact validity.
##
## Three review findings are pinned here with measurements, not prose:
##
## 1. A whole frame of `_physics_process()` runs BEFORE the physics step, so the
##    adapter's sample is a PRE-STEP snapshot. Proof: set an exact pose on frame
##    A and sample in the same frame - the value is bit-exact. If the sample were
##    taken after `_integrate_forces()` it would already contain 0.5*g*dt^2
##    (~1.4 mm) of this frame's fall.
## 2. The motion state and the command belong to the same sample:
##    `state.tick == command.sequence`.
## 3. `RigidBody3D.angular_velocity` is WORLD space, not body-local. Proof: a body
##    rotated 90 deg about +Z given `(0, 2, 0)` rotates about world +Y. The adapter
##    therefore copies the property without any basis transform.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_adapter/verify_sampling_timing.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const P0 := Vector3(12.0, 321.0, -7.0)
const ANGULAR_FRAMES := 20

var _fails: int = 0
var _checks: int = 0
var _level: Node3D
var _body: MMTHeliBody
var _ctrl: MMTHeliPlayerController
var _motion: MH6MotionStateAdapter
var _stage: String = "boot"
var _frame: int = 0
var _finished: bool = false

var _pre_pos: Vector3 = Vector3.ZERO
var _pre_velocity: Vector3 = Vector3.ZERO
var _ang_before: Quaternion = Quaternion.IDENTITY
var _ang_sample: Vector3 = Vector3.ZERO


func _initialize() -> void:
	print("SAMPLING_TIMING godot=%s" % Engine.get_version_info()["string"])
	var packed: PackedScene = load(LEVEL) as PackedScene
	if packed == null:
		_fail("TIMING_LEVEL", "cannot load %s" % LEVEL)
		_done()
		return
	_level = packed.instantiate() as Node3D
	root.add_child(_level)


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	_frame += 1
	match _stage:
		"boot":
			_boot()
		"pre_set":
			_stage_pre_set()
		"pre_check":
			_stage_pre_check()
		"angular_set":
			_stage_angular_set()
		"angular_run":
			_stage_angular_run()
		"angular_check":
			_stage_angular_check()
		"ground":
			_stage_ground()
		_:
			_done()
	# Returning true from SceneTree._physics_process quits the main loop.
	return _finished


func _boot() -> void:
	_body = _level.get_node_or_null("MMTHeliBody") as MMTHeliBody
	_ctrl = _level.get_node_or_null("MMTHeliPlayerController") as MMTHeliPlayerController
	if _body == null:
		_fail("TIMING_LEVEL", "no MMTHeliBody")
		_done()
		return
	_check("TIMING_LEVEL", _ctrl != null, "controller=%s" % ("yes" if _ctrl != null else "no"))
	_body.can_sleep = false
	_body.sleeping = false
	_body.wind_enabled = false
	_motion = MH6MotionStateAdapter.new()
	_check("TIMING_BIND", _motion.bind(_body), "bound")
	# Frame A: place the body at an exact pose with zero velocity and gravity on.
	_body.gravity_scale = 1.0
	_body.global_transform = Transform3D(Basis.IDENTITY, P0)
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	var s: VehicleMotionState = _motion.sample(1)
	_pre_pos = s.position
	_pre_velocity = s.linear_velocity
	_stage = "pre_check"


func _stage_pre_set() -> void:
	_stage = "pre_check"


## The sample taken on the SAME frame as the pose write must be bit-exact.
func _stage_pre_check() -> void:
	_check("TIMING_PRE_STEP_EXACT", _pre_pos.is_equal_approx(P0) and _pre_pos.distance_to(P0) < 1e-9,
		"sampled=(%.6f, %.6f, %.6f) set=(%.6f, %.6f, %.6f)" % [
			_pre_pos.x, _pre_pos.y, _pre_pos.z, P0.x, P0.y, P0.z])
	_check("TIMING_PRE_STEP_ZERO_VELOCITY", _pre_velocity.length() < 1e-9,
		"velocity=%.9f" % _pre_velocity.length())
	# Frame B: the body really does move once a step has run, so the bit-exact
	# match above was not caused by physics being switched off.
	var s: VehicleMotionState = _motion.sample(2)
	var fall: float = P0.y - s.position.y
	var dt: float = 1.0 / float(Engine.physics_ticks_per_second)
	_check("TIMING_BODY_MOVES_AFTER_STEP", fall > 1e-5 and absf(s.linear_velocity.y) < 4.0 * 9.8 * dt,
		"fall=%.6f m vy=%.4f max_vy=%.4f" % [fall, s.linear_velocity.y, 4.0 * 9.8 * dt])

	_test_tick_pairing()
	_stage = "angular_set"


## `state.tick` and `command.sequence` must identify the same sample.
func _test_tick_pairing() -> void:
	var adapter := MH6VehicleAdapter.new()
	var bound: bool = adapter.bind(_body, _ctrl)
	_check("TIMING_PAIR_BIND", bound, "bound=%s" % str(bound))
	adapter.sample_once()
	var st: VehicleMotionState = adapter.get_motion_state()
	var cmd: VehicleCommand = adapter.get_command()
	_check("TIMING_TICK_PAIRS_COMMAND", st.tick == cmd.sequence,
		"state.tick=%d command.sequence=%d" % [st.tick, cmd.sequence])
	adapter.sample_once()
	var st2: VehicleMotionState = adapter.get_motion_state()
	var cmd2: VehicleCommand = adapter.get_command()
	_check("TIMING_TICK_PAIRS_COMMAND_NEXT", st2.tick == cmd2.sequence and st2.tick == 2,
		"state.tick=%d command.sequence=%d" % [st2.tick, cmd2.sequence])
	adapter.free()


func _stage_angular_set() -> void:
	_body.gravity_scale = 0.0
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	# Rotate the airframe 90 deg about +Z, then spin it about the WORLD +Y axis.
	_body.global_transform = Transform3D(Basis(Vector3(0, 0, 1), PI * 0.5), P0)
	_body.angular_velocity = Vector3(0.0, 2.0, 0.0)
	var s: VehicleMotionState = _motion.sample(3)
	_ang_sample = s.angular_velocity
	_ang_before = _body.global_transform.basis.get_rotation_quaternion()
	_stage = "angular_run"
	_frame = 0


func _stage_angular_run() -> void:
	if _frame >= ANGULAR_FRAMES:
		_stage = "angular_check"


func _stage_angular_check() -> void:
	_check("TIMING_ANGULAR_COPIED_AS_IS", _ang_sample.is_equal_approx(Vector3(0, 2, 0)),
		"sampled=(%.6f, %.6f, %.6f)" % [_ang_sample.x, _ang_sample.y, _ang_sample.z])

	var after: Quaternion = _body.global_transform.basis.get_rotation_quaternion()
	var dq: Quaternion = after * _ang_before.inverse()
	var axis: Vector3 = dq.get_axis()
	var angle: float = dq.get_angle()
	var dt: float = 1.0 / float(Engine.physics_ticks_per_second)
	var expect_angle: float = 2.0 * dt * float(ANGULAR_FRAMES)
	_check("TIMING_ANGULAR_AXIS_WORLD", absf(axis.dot(Vector3.UP)) > 0.99,
		"axis=(%.3f, %.3f, %.3f) dot_up=%.4f" % [axis.x, axis.y, axis.z, axis.dot(Vector3.UP)])
	_check("TIMING_ANGULAR_RATE_MATCHES", absf(angle - expect_angle) < 0.05 * expect_angle,
		"angle=%.4f rad expected=%.4f rad" % [angle, expect_angle])
	# The body is genuinely rotated, so "world axis" is a real test of the property.
	var up_after: Vector3 = _body.global_transform.basis.y
	_check("TIMING_BODY_IS_ROTATED", up_after.distance_to(Vector3.UP) > 0.5,
		"body_up=(%.3f, %.3f, %.3f)" % [up_after.x, up_after.y, up_after.z])
	_stage = "ground"


func _stage_ground() -> void:
	var s: VehicleMotionState = _motion.sample(4)
	_check("TIMING_GROUND_CONTACT_FALSE", not s.ground_contact, "ground_contact=false")
	_check("TIMING_GROUND_CONTACT_UNKNOWN", not s.ground_contact_valid,
		"ground_contact_valid=false (unknown, not airborne)")
	_check("TIMING_GROUND_CONTACT_STATUS",
		_motion.field_status(&"ground_contact") == MH6AdapterTypes.FieldStatus.UNAVAILABLE and
		_motion.field_status(&"ground_contact_valid") == MH6AdapterTypes.FieldStatus.AVAILABLE,
		"contact=%s validity=%s" % [
			MH6AdapterTypes.status_name(_motion.field_status(&"ground_contact")),
			MH6AdapterTypes.status_name(_motion.field_status(&"ground_contact_valid"))])
	var copy: VehicleMotionState = _motion.copy_state()
	_check("TIMING_COPY_KEEPS_FLAG", not copy.ground_contact_valid and copy.tick == 4,
		"copy tick=%d valid=%s" % [copy.tick, str(copy.ground_contact_valid)])
	_done()


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("TIMING %s %s -> %s" % [name, detail, "PASS" if ok else "FAIL"])


func _fail(name: String, detail: String) -> void:
	_check(name, false, detail)


func _done() -> void:
	if _finished:
		return
	_finished = true
	print("TIMING SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_SAMPLING_TIMING DONE fails=%d" % _fails)
	quit(0 if _fails == 0 else 1)
