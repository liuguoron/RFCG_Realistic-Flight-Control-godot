extends SceneTree

## Phase 2B-03 acceptance, group A + the independent application comparison
## demanded by the task book §3.2 (AC01, AC02, AC04, AC11).
##
## Two identical rigid bodies, off the world origin, rotated about Y, with a
## NON-ZERO body-local centre of mass. Both receive the same three contributions:
## one eccentric force (lever arm), one pure torque, one central force. Body A
## applies them the legacy way, body B through VehicleForceAccumulator. The two
## motions must agree to 1e-6, and the accumulator's summed torque must equal the
## analytic sum((P - COM) x F) + sum(tau) evaluated independently in this file.
##
## Run: --headless --fixed-fps 60 --path . -s res://tests/vehicle_framework/force_ownership/verify_accumulator_application.gd

const PROBE = preload("res://tests/vehicle_framework/force_ownership/fixtures/ownership_probe_body.gd")

const COMP_LOCAL := Vector3(0.42, 0.31, -0.27)
const POSE_ORIGIN := Vector3(120.0, 405.0, -60.0)
const POSE_BASIS := Basis(Vector3.UP, 0.7)
const TOTAL_FRAMES := 90
const EPS := 1.0e-6

var _body_legacy: RigidBody3D
var _body_acc: RigidBody3D
var _rows: Array = []
var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _stage: int = 0
var _done: bool = false
var _pose_com: Vector3 = Vector3.ZERO
var _contribs: Array[Dictionary] = []


func _initialize() -> void:
	_body_legacy = _make_body(PROBE.Mode.LEGACY)
	_body_acc = _make_body(PROBE.Mode.ACCUMULATOR)
	root.add_child(_body_legacy)
	root.add_child(_body_acc)


func _make_body(mode: int) -> RigidBody3D:
	var body: RigidBody3D = PROBE.new()
	body.mode = mode
	body.mass = 1200.0
	body.gravity_scale = 0.0
	body.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	body.linear_damp = 0.0
	body.angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	body.angular_damp = 0.0
	body.can_sleep = false
	body.collision_layer = 0
	body.collision_mask = 0
	body.center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	body.center_of_mass = COMP_LOCAL
	var shape: CollisionShape3D = CollisionShape3D.new()
	var box: BoxShape3D = BoxShape3D.new()
	box.size = Vector3(2.0, 2.0, 6.0)
	shape.shape = box
	body.add_child(shape)
	return body


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	_frame += 1
	match _stage:
		0:
			_pose_bodies()
			_stage = 1
		1:
			_build_contributions()
			_body_legacy.contributions = _contribs
			_body_acc.contributions = _contribs
			_body_legacy.enabled = true
			_body_acc.enabled = true
			_stage = 2
		_:
			if _frame >= TOTAL_FRAMES:
				_evaluate()
				_done = true
	return _done


func _pose_bodies() -> void:
	var xform := Transform3D(POSE_BASIS, POSE_ORIGIN)
	for body: RigidBody3D in [_body_legacy, _body_acc]:
		body.global_transform = xform
		body.linear_velocity = Vector3.ZERO
		body.angular_velocity = Vector3.ZERO
	_pose_com = POSE_ORIGIN + POSE_BASIS * COMP_LOCAL


func _build_contributions() -> void:
	_contribs = [
		{
			"force_local": Vector3(0.0, 12000.0, 0.0),
			"torque_local": Vector3.ZERO,
			"position_local": Vector3(0.0, 2.2, -0.7),
			"source": &"test.eccentric_force",
			"at_com": false,
		},
		{
			"force_local": Vector3.ZERO,
			"torque_local": Vector3(0.0, 250.0, 0.0),
			"position_local": Vector3.ZERO,
			"source": &"test.pure_torque",
			"at_com": true,
		},
		{
			"force_local": Vector3(0.0, 0.0, -300.0),
			"torque_local": Vector3.ZERO,
			"position_local": Vector3.ZERO,
			"source": &"test.central_force",
			"at_com": true,
		},
	]


## Analytic force/torque for the FIRST frame, evaluated at the un-moved pose.
func _analytic() -> Array[Vector3]:
	# Use the basis and COM the physics server actually reported on the first
	# frame: POSE_BASIS is float64 and would differ from the float32 state by
	# ~1e-9, which is 1e-5 N on a 12 kN force.
	var basis: Basis = _body_acc.first_basis
	var com: Vector3 = _body_acc.first_com
	var origin: Vector3 = _body_acc.first_origin
	var force_sum: Vector3 = Vector3.ZERO
	var torque_sum: Vector3 = Vector3.ZERO
	for c: Dictionary in _contribs:
		var f: Vector3 = basis * (c["force_local"] as Vector3)
		force_sum += f
		torque_sum += basis * (c["torque_local"] as Vector3)
		if not c["at_com"]:
			var point: Vector3 = origin + basis * (c["position_local"] as Vector3)
			torque_sum += (point - com).cross(f)
	return [force_sum, torque_sum]


func _evaluate() -> void:
	var expected: Array[Vector3] = _analytic()
	_check("A01_FORCE_SUM",
			_body_acc.first_force.distance_to(expected[0]) < EPS,
			"acc=%s expected=%s" % [_v(_body_acc.first_force), _v(expected[0])])
	_check("A02_TORQUE_SUM",
			_body_acc.first_torque.distance_to(expected[1]) < EPS,
			"acc=%s expected=%s" % [_v(_body_acc.first_torque), _v(expected[1])])
	_check("A03_COM_IS_WORLD_POSITION",
			_body_acc.first_com.distance_to(_pose_com) < 1.0e-4,
			"com=%s pose_com=%s |com-origin|=%.4f" % [
				_v(_body_acc.first_com), _v(_pose_com),
				_body_acc.first_com.distance_to(POSE_ORIGIN)])
	_check("A03_COM_NOT_BODY_ORIGIN",
			_body_acc.first_com.distance_to(POSE_ORIGIN) > 0.3,
			"offset=%.4f m" % _body_acc.first_com.distance_to(POSE_ORIGIN))
	_check("A03_COM_LOCAL_PRESERVED",
			_body_acc.last_com_local.distance_to(COMP_LOCAL) < 1.0e-5,
			"com_local=%s" % _v(_body_acc.last_com_local))
	# The lever arm must appear once: the eccentric force alone gives r x F,
	# the pure torque adds itself, the central force adds nothing.
	var basis: Basis = _body_acc.first_basis
	var com: Vector3 = _body_acc.first_com
	var hub: Vector3 = _body_acc.first_origin + basis * (_contribs[0]["position_local"] as Vector3)
	var lever: Vector3 = (hub - com).cross(basis * (_contribs[0]["force_local"] as Vector3))
	var expected_no_central: Vector3 = basis * (_contribs[1]["torque_local"] as Vector3) + lever
	_check("A04_LEVER_ARM_COUNTED_ONCE",
			expected[1].distance_to(expected_no_central) < EPS
				and _body_acc.first_torque.distance_to(lever * 2.0) > 1.0,
			"tau=%s lever=%s" % [_v(expected[1]), _v(lever)])
	_check("A05_CENTRAL_FORCE_ADDS_NO_TORQUE",
			_central_force_torque() == Vector3.ZERO,
			"force at COM -> torque=%s" % _v(_central_force_torque()))
	_check("A06_PURE_TORQUE_ADDS_NO_FORCE",
			_pure_torque_force() == Vector3.ZERO,
			"pure torque -> force=%s" % _v(_pure_torque_force()))
	# A07: begin_frame() must clear the previous frame's contributions.
	var acc := VehicleForceAccumulator.new()
	acc.begin_frame(_pose_com)
	acc.add_force(Vector3(1, 0, 0), Vector3.ZERO, _pose_com, &"t1", true)
	acc.add_force(Vector3(2, 0, 0), Vector3.ZERO, _pose_com, &"t2", true)
	var before_clear: int = acc.count()
	acc.begin_frame(_pose_com)
	var after_clear: int = acc.count()
	var force_after_clear: Vector3 = acc.total_force_world()
	_check("A07_BEGIN_FRAME_CLEARS",
			before_clear == 2 and after_clear == 0 and force_after_clear == Vector3.ZERO,
			"before=%d after=%d force=%s" % [before_clear, after_clear, _v(force_after_clear)])
	# A08: the pool is reused, not rebuilt. Same capacity at the end as at the
	# first frame, with no growth even though 88 frames were applied.
	var capacity_now: int = _body_acc.accumulator.pool_capacity()
	var count_now: int = _body_acc.accumulator.count()
	_check("A08_POOL_REUSED",
			capacity_now == _body_acc.first_pool_capacity and count_now == _contribs.size(),
			"capacity_first=%d capacity_now=%d count=%d" % [
				_body_acc.first_pool_capacity, capacity_now, count_now])
	# Independent A/B on the simulated result.
	_check("AB_LINEAR_VELOCITY",
			_body_legacy.linear_velocity.distance_to(_body_acc.linear_velocity) < EPS,
			"legacy=%s acc=%s" % [_v(_body_legacy.linear_velocity), _v(_body_acc.linear_velocity)])
	_check("AB_ANGULAR_VELOCITY",
			_body_legacy.angular_velocity.distance_to(_body_acc.angular_velocity) < EPS,
			"legacy=%s acc=%s" % [_v(_body_legacy.angular_velocity), _v(_body_acc.angular_velocity)])
	_check("AB_POSITION",
			_body_legacy.global_position.distance_to(_body_acc.global_position) < EPS,
			"legacy=%s acc=%s" % [_v(_body_legacy.global_position), _v(_body_acc.global_position)])
	_check("AB_ORIENTATION",
			absf(_body_legacy.global_transform.basis.get_rotation_quaternion().dot(
				_body_acc.global_transform.basis.get_rotation_quaternion())) > 1.0 - EPS,
			"quat dot=%.9f" % absf(_body_legacy.global_transform.basis.get_rotation_quaternion().dot(
				_body_acc.global_transform.basis.get_rotation_quaternion())))
	_check("AB_MOVED",
			_body_acc.linear_velocity.length() > 3.0 and _body_acc.angular_velocity.length() > 0.1,
			"v=%.3f w=%.3f (the comparison is not between two idle bodies)" % [
				_body_acc.linear_velocity.length(), _body_acc.angular_velocity.length()])
	_check("AB_SINGLE_APPLICATION_PER_FRAME",
			_body_acc.accumulator.applications_total == _body_acc.applied_frames,
			"applications=%d frames=%d" % [
				_body_acc.accumulator.applications_total, _body_acc.applied_frames])
	_check("AB_FRAME_COUNT",
			_body_acc.applied_frames >= TOTAL_FRAMES - 4,
			"frames=%d expected~%d" % [_body_acc.applied_frames, TOTAL_FRAMES])
	_write_csv()
	print("ACC_APPLICATION checks=%d fails=%d" % [_checks, _fails])
	print("ACC_RESULT %s" % ("PASS" if _fails == 0 else "FAIL"))


## Evidence file for the delivery package: one row per check (RFC 4180 quoted).
func _write_csv() -> void:
	var dir: String = "res://tests/vehicle_framework/output"
	DirAccess.make_dir_recursive_absolute(ProjectSettings.globalize_path(dir))
	var path: String = dir + "/accumulator_application_test.csv"
	var f: FileAccess = FileAccess.open(path, FileAccess.WRITE)
	if f == null:
		push_warning("ACC_APPLICATION cannot write %s" % path)
		return
	f.store_line("check,detail,result")
	for row: Array in _rows:
		f.store_line("%s,%s,%s" % [_field(String(row[0])), _field(String(row[1])),
			String(row[2])])
	f.close()
	print("ACC_APPLICATION_CSV rows=%d -> %s" % [_rows.size(), path])


static func _field(value: String) -> String:
	if value.contains(",") or value.contains("\"") or value.contains("\n"):
		return "\"" + value.replace("\"", "\"\"") + "\""
	return value


## Independent of the airframe: a single force pushed exactly at the COM must
## resolve to zero torque, or apply_to() would be double counting.
func _central_force_torque() -> Vector3:
	var acc := VehicleForceAccumulator.new()
	acc.begin_frame(_pose_com)
	acc.add_force(Vector3(0.0, 5000.0, 0.0), Vector3.ZERO, _pose_com, &"central", true)
	return acc.total_torque_world()


## Independent of the airframe: a pure torque must add no linear force.
func _pure_torque_force() -> Vector3:
	var acc := VehicleForceAccumulator.new()
	acc.begin_frame(_pose_com)
	acc.add_force(Vector3.ZERO, Vector3(0.0, 900.0, 0.0), _pose_com, &"torque", true)
	return acc.total_force_world()


func _check(name: String, cond: bool, detail: String) -> void:
	_checks += 1
	if not cond:
		_fails += 1
	_rows.append([name, detail, "PASS" if cond else "FAIL"])
	print("%s %s -> %s" % [name, detail, "PASS" if cond else "FAIL"])


func _v(v: Vector3) -> String:
	return "(%.6f, %.6f, %.6f)" % [v.x, v.y, v.z]





