extends SceneTree

## Phase 2B-03 acceptance, group C: six scenarios flown twice in one process,
## LEGACY_REFERENCE then ACCUMULATOR, frame by frame (AC09, and the F1-F4
## contribution comparison AC03).
##
## Both passes share the same initial conditions, the same action schedule and
## the same shadow recorder. LEGACY applies F1-F4 the pre-2B-03 way; ACCUMULATOR
## submits them and the body applies the sum once. The two trajectories must agree
## inside the task book §7.4 thresholds - unfiltered, not rounded, not widened.
##
## Run: --headless --fixed-fps 60 --path . -s res://tests/vehicle_framework/force_ownership/verify_force_ownership_ab.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const OUT_DIR := "res://tests/vehicle_framework/output"

## §7.4 thresholds. Absolute, in SI units, never relaxed.
const TOL_FORCE := 1.0e-5
const TOL_TORQUE := 1.0e-5
const TOL_POSITION_APPLICATION := 1.0e-6
const TOL_FORCE_SUM := 1.0e-5
const TOL_TORQUE_SUM := 1.0e-5
const TOL_POSITION := 1.0e-4
const TOL_ATTITUDE := 1.0e-4
const TOL_LINEAR := 1.0e-4
const TOL_ANGULAR := 1.0e-4
const TOL_RPM := 1.0e-3

## Per-frame columns: 19 aircraft + 4 sources x (force 3, torque 3, position 3,
## valid 1) + contribution count = 19 + 40 + 1 = 60.
const COL_COUNT := 60

const ACTIONS := ["pitch_fwd", "pitch_back", "roll_left", "roll_right",
		"yaw_left", "yaw_right", "collective_up", "collective_down"]

const SCENARIOS := [
	{"name": "S1_ENGINE_OFF", "frames": 90, "engine": false,
		"actions": []},
	{"name": "S2_HOVER", "frames": 120, "engine": true,
		"actions": []},
	{"name": "S3_PITCH_ROLL", "frames": 120, "engine": true,
		"actions": [[20, "pitch_fwd", true], [50, "pitch_fwd", false],
				[60, "roll_right", true], [90, "roll_right", false]]},
	{"name": "S4_YAW", "frames": 120, "engine": true,
		"actions": [[20, "yaw_right", true], [60, "yaw_right", false]]},
	{"name": "S5_FORWARD", "frames": 150, "engine": true,
		"actions": [[20, "pitch_fwd", true]]},
	{"name": "S6_COMBINED", "frames": 150, "engine": true,
		"actions": [[20, "pitch_fwd", true], [22, "roll_right", true],
				[50, "pitch_fwd", false], [52, "roll_right", false],
				[60, "yaw_left", true], [90, "yaw_left", false],
				[100, "pitch_back", true], [120, "pitch_back", false]]},
]

var _checks: int = 0
var _fails: int = 0
var _scenario: int = 0
var _pass: int = 0
var _mode: int = 0
var _frame: int = 0
var _level: Node3D
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder
var _samples: Array = [[], []]
var _report: FileAccess
var _worst_force: float = 0.0
var _worst_torque: float = 0.0
var _worst_position_application: float = 0.0
var _worst_force_sum: float = 0.0
var _worst_torque_sum: float = 0.0
var _worst_position: float = 0.0
var _worst_attitude: float = 0.0
var _worst_linear: float = 0.0
var _worst_angular: float = 0.0
var _worst_rpm: float = 0.0
var _scenario_rows: int = 0
var _finished: bool = false


func _initialize() -> void:
	print("FORCE_OWNERSHIP_AB godot=%s" % Engine.get_version_info()["string"])
	_report = FileAccess.open(OUT_DIR + "/force_ownership_ab_summary.csv", FileAccess.WRITE)
	if _report != null:
		_report.store_line(
				"scenario,frames,max_force_diff,max_torque_diff,max_application_diff,"
				+ "max_force_sum_diff,max_torque_sum_diff,max_position_diff,"
				+ "max_attitude_diff,max_linear_diff,max_angular_diff,max_rpm_diff,result")


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _scenario >= SCENARIOS.size():
		_finish()
		return true
	if _level == null:
		_start_pass()
		return false
	_frame += 1
	_apply_actions()
	_collect(
			MMTHeliBody.ForceApplicationMode.ACCUMULATOR if _mode == 1 \
					else MMTHeliBody.ForceApplicationMode.LEGACY_REFERENCE)
	var frames: int = SCENARIOS[_scenario]["frames"]
	if _frame >= frames:
		_end_pass()
	return false


func _start_pass() -> void:
	var spec: Dictionary = SCENARIOS[_scenario]
	_frame = 0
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
	_body.input_mixer.assist_policy = 0
	_body.input_mixer.mouse_uses_direct_collective = false
	_body.input_mixer.vertical_mode = 1
	_body.input_mixer.altitude.target_alt = START_ALT
	if spec["engine"]:
		var ts: MMTTurboshaftComponent = _body.turboshaft
		ts.request_start()
		ts.run_state = MMTTurboshaftComponent.RunState.RUNNING
		ts.current_rpm = ts.target_rpm
		_spin_rotor(_body.main_rotor)
		_spin_rotor(_body.tail_rotor)
	else:
		_body.turboshaft.run_state = MMTTurboshaftComponent.RunState.OFF
		_body.turboshaft.current_rpm = 0.0
		_body.main_rotor.rotor_rpm = 0.0
		_body.main_rotor.spin_vel = 0.0
		_body.tail_rotor.rotor_rpm = 0.0
		_body.tail_rotor.spin_vel = 0.0
	_body.set_force_application_mode(
			MMTHeliBody.ForceApplicationMode.ACCUMULATOR if _mode == 1 \
					else MMTHeliBody.ForceApplicationMode.LEGACY_REFERENCE)
	_rec = MH6ForceShadowRecorder.new()
	_rec.enabled = true  # contribution capture only: no exporter, so no CSV
	_body.force_shadow = _rec
	_body.main_rotor.force_shadow = _rec
	_body.tail_rotor.force_shadow = _rec
	_samples[_mode] = []


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _end_pass() -> void:
	_release_all()
	if _body.force_shadow != null:
		_body.force_shadow = null
		_body.main_rotor.force_shadow = null
		_body.tail_rotor.force_shadow = null
	_level.queue_free()
	_level = null
	_body = null
	_rec = null
	if _mode == 0:
		_mode = 1
	else:
		_mode = 0
		_compare_pass()
		_scenario += 1


## An action is held from its press frame until its release frame. The schedule is
## a small state machine: walk it in order and keep the last transition applied.
func _apply_actions() -> void:
	var held: Dictionary = {}
	for action: String in ACTIONS:
		held[action] = false
	for entry: Array in SCENARIOS[_scenario]["actions"]:
		if entry[0] <= _frame:
			held[entry[1]] = entry[2]
	for action: String in ACTIONS:
		if held[action]:
			Input.action_press(action)
		else:
			Input.action_release(action)


func _release_all() -> void:
	for action: String in ACTIONS:
		Input.action_release(action)


func _collect(mode: int) -> void:
	var acc: VehicleForceAccumulator = _body.force_accumulator
	var row: PackedFloat64Array = PackedFloat64Array()
	row.resize(COL_COUNT)
	var basis: Basis = _body.global_transform.basis
	var q: Quaternion = basis.get_rotation_quaternion()
	row[0] = _body.global_position.x
	row[1] = _body.global_position.y
	row[2] = _body.global_position.z
	row[3] = q.x
	row[4] = q.y
	row[5] = q.z
	row[6] = q.w
	row[7] = _body.linear_velocity.x
	row[8] = _body.linear_velocity.y
	row[9] = _body.linear_velocity.z
	row[10] = _body.angular_velocity.x
	row[11] = _body.angular_velocity.y
	row[12] = _body.angular_velocity.z
	row[13] = _body.main_rotor.rotor_rpm
	row[14] = _body.tail_rotor.rotor_rpm
	row[15] = _body.turboshaft.current_rpm if _body.turboshaft != null else 0.0
	row[16] = _body.main_rotor.current_collective
	row[17] = _body.main_rotor.spin_vel
	row[18] = _body.tail_rotor.spin_vel
	var frame: MH6ForceShadowFrame = _rec.frame
	var index: int = 19
	for src: int in MH6ForceShadowTypes.SOURCE_COUNT:
		var record: MH6ForceShadowTypes.Record = frame.find(src)
		if record == null or not record.is_valid():
			for k: int in 9:
				row[index + k] = 0.0
			row[index + 9] = 0.0
		else:
			row[index + 0] = record.force_world.x
			row[index + 1] = record.force_world.y
			row[index + 2] = record.force_world.z
			row[index + 3] = record.torque_world.x
			row[index + 4] = record.torque_world.y
			row[index + 5] = record.torque_world.z
			row[index + 6] = record.application_position_world.x
			row[index + 7] = record.application_position_world.y
			row[index + 8] = record.application_position_world.z
			row[index + 9] = 1.0
		index += 10
	row[59] = float(acc.count())
	_samples[mode].append(row)


func _compare_pass() -> void:
	var a: Array = _samples[0]
	var b: Array = _samples[1]
	var spec: Dictionary = SCENARIOS[_scenario]
	var name: String = spec["name"]
	var n: int = mini(a.size(), b.size())
	_check(name + "_FRAME_COUNT", a.size() == b.size() and n >= spec["frames"] - 3,
			"legacy=%d accumulator=%d" % [a.size(), b.size()])
	var worst_force: float = 0.0
	var worst_torque: float = 0.0
	var worst_app: float = 0.0
	var worst_force_sum: float = 0.0
	var worst_torque_sum: float = 0.0
	var worst_pos: float = 0.0
	var worst_att: float = 0.0
	var worst_lin: float = 0.0
	var worst_ang: float = 0.0
	var worst_rpm: float = 0.0
	var status_mismatch: int = 0
	var source_frames: Array[int] = [0, 0, 0, 0]
	for f: int in n:
		var ra: PackedFloat64Array = a[f]
		var rb: PackedFloat64Array = b[f]
		worst_pos = maxf(worst_pos, _dist3(ra, rb, 0))
		worst_att = maxf(worst_att, _quat_diff(ra, rb))
		worst_lin = maxf(worst_lin, _dist3(ra, rb, 7))
		worst_ang = maxf(worst_ang, _dist3(ra, rb, 10))
		worst_rpm = maxf(worst_rpm, maxf(maxf(absf(ra[13] - rb[13]), absf(ra[14] - rb[14])),
				absf(ra[15] - rb[15])))
		var idx: int = 19
		for src: int in MH6ForceShadowTypes.SOURCE_COUNT:
			var va: float = ra[idx + 9]
			var vb: float = rb[idx + 9]
			if va != vb:
				status_mismatch += 1
			elif va > 0.5:
				source_frames[src] += 1
				worst_force = maxf(worst_force, _dist3(ra, rb, idx))
				worst_torque = maxf(worst_torque, _dist3(ra, rb, idx + 3))
				worst_app = maxf(worst_app, _dist3(ra, rb, idx + 6))
			idx += 10
	var sums_ok: bool = true
	if a.size() > 0 and b.size() > 0:
		worst_force_sum = _sum_diff(a, b, 0, 3)
		worst_torque_sum = _sum_diff(a, b, 3, 3)
	_check(name + "_STATUS_MATCH", status_mismatch == 0,
			"source validity mismatches=%d" % status_mismatch)
	if spec["engine"]:
		# F1/F3 are skipped while their lift is under the 1 N threshold, which is
		# exactly the first frame of a spun-up rotor: allow that one frame.
		_check(name + "_F1_F2_F3_PRESENT",
				source_frames[0] >= n - 2 and source_frames[1] == n
					and source_frames[2] >= n - 2,
				"F1=%d F2=%d F3=%d of %d" % [source_frames[0], source_frames[1],
					source_frames[2], n])
	else:
		# Stopped rotors: no lift contribution at all, but the reaction torque and
		# the fuselage drag still exist. This is the "nothing to migrate" case.
		_check(name + "_F1_F3_ABSENT_WITH_STOPPED_ROTORS",
				source_frames[0] == 0 and source_frames[2] == 0
					and source_frames[1] == n,
				"F1=%d F2=%d F3=%d of %d" % [source_frames[0], source_frames[1],
					source_frames[2], n])
	# F4's only gate is speed > 0.2 m/s: prove the count follows the speed trace
	# instead of asserting a fixed number.
	var above: int = _frames_above_speed(a)
	_check(name + "_F4_SPEED_GATE", absi(source_frames[3] - above) <= 2,
			"F4 frames=%d, frames with |v|>0.2=%d" % [source_frames[3], above])
	if name == "S5_FORWARD":
		_check("S5_F4_PRESENT_IN_FLIGHT", source_frames[3] > n / 2,
				"F4 frames=%d of %d at speed=%.2f m/s" % [
					source_frames[3], n, _peak_speed(a)])
	_check(name + "_FORCE_DIFF", worst_force <= TOL_FORCE,
			"max=%s N tol=%s" % [_sci(worst_force), _sci(TOL_FORCE)])
	_check(name + "_TORQUE_DIFF", worst_torque <= TOL_TORQUE,
			"max=%s N.m tol=%s" % [_sci(worst_torque), _sci(TOL_TORQUE)])
	_check(name + "_APPLICATION_DIFF", worst_app <= TOL_POSITION_APPLICATION,
			"max=%s m tol=%s" % [_sci(worst_app), _sci(TOL_POSITION_APPLICATION)])
	_check(name + "_POSITION_DIFF", worst_pos <= TOL_POSITION,
			"max=%s m tol=%s" % [_sci(worst_pos), _sci(TOL_POSITION)])
	_check(name + "_ATTITUDE_DIFF", worst_att <= TOL_ATTITUDE,
			"max=%s rad tol=%s" % [_sci(worst_att), _sci(TOL_ATTITUDE)])
	_check(name + "_LINEAR_DIFF", worst_lin <= TOL_LINEAR,
			"max=%s m/s tol=%s" % [_sci(worst_lin), _sci(TOL_LINEAR)])
	_check(name + "_ANGULAR_DIFF", worst_ang <= TOL_ANGULAR,
			"max=%s rad/s tol=%s" % [_sci(worst_ang), _sci(TOL_ANGULAR)])
	_check(name + "_RPM_DIFF", worst_rpm <= TOL_RPM,
			"max=%s rpm tol=%s" % [_sci(worst_rpm), _sci(TOL_RPM)])
	_worst_force = maxf(_worst_force, worst_force)
	_worst_torque = maxf(_worst_torque, worst_torque)
	_worst_position_application = maxf(_worst_position_application, worst_app)
	_worst_force_sum = maxf(_worst_force_sum, worst_force_sum)
	_worst_torque_sum = maxf(_worst_torque_sum, worst_torque_sum)
	_worst_position = maxf(_worst_position, worst_pos)
	_worst_attitude = maxf(_worst_attitude, worst_att)
	_worst_linear = maxf(_worst_linear, worst_lin)
	_worst_angular = maxf(_worst_angular, worst_ang)
	_worst_rpm = maxf(_worst_rpm, worst_rpm)
	_scenario_rows += n
	if _report != null:
		_report.store_line("%s,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s" % [
			name, n, _sci(worst_force), _sci(worst_torque), _sci(worst_app),
			_sci(worst_force_sum), _sci(worst_torque_sum), _sci(worst_pos),
			_sci(worst_att), _sci(worst_lin), _sci(worst_ang), _sci(worst_rpm),
			"PASS" if _fails == 0 else "FAIL"])


func _frames_above_speed(rows: Array) -> int:
	var n: int = 0
	for row: PackedFloat64Array in rows:
		if sqrt(row[7] * row[7] + row[8] * row[8] + row[9] * row[9]) > 0.2:
			n += 1
	return n


func _peak_speed(rows: Array) -> float:
	var peak: float = 0.0
	for row: PackedFloat64Array in rows:
		peak = maxf(peak, sqrt(row[7] * row[7] + row[8] * row[8] + row[9] * row[9]))
	return peak


func _dist3(a: PackedFloat64Array, b: PackedFloat64Array, i: int) -> float:
	var dx: float = a[i] - b[i]
	var dy: float = a[i + 1] - b[i + 1]
	var dz: float = a[i + 2] - b[i + 2]
	return sqrt(dx * dx + dy * dy + dz * dz)


## Rotation angle between two frames, in radians.
##
## Both quaternions are NORMALISED first: Basis.get_rotation_quaternion() on a
## basis that has drifted slightly off orthonormal over a long integration is not
## exactly unit length, and comparing raw dots then reports the length drift
## (~7e-8) as an angle (~7e-4 rad) that does not exist. Measured: identical frames
## printed to 9 decimals, "angle" 7.4e-4 rad, real difference 0.
func _quat_diff(a: PackedFloat64Array, b: PackedFloat64Array) -> float:
	var qa: Quaternion = Quaternion(a[3], a[4], a[5], a[6]).normalized()
	var qb: Quaternion = Quaternion(b[3], b[4], b[5], b[6]).normalized()
	var dot: float = absf(qa.dot(qb))
	return 2.0 * acos(clampf(dot, 0.0, 1.0))


func _sum_diff(a: Array, b: Array, col: int, count: int) -> float:
	var worst: float = 0.0
	for f: int in mini(a.size(), b.size()):
		var ra: PackedFloat64Array = a[f]
		var rb: PackedFloat64Array = b[f]
		var sa: Vector3 = _sum_sources(ra, col)
		var sb: Vector3 = _sum_sources(rb, col)
		worst = maxf(worst, sa.distance_to(sb))
	return worst


func _sum_sources(row: PackedFloat64Array, col: int) -> Vector3:
	var out: Vector3 = Vector3.ZERO
	var idx: int = 19
	for src: int in MH6ForceShadowTypes.SOURCE_COUNT:
		if row[idx + 9] > 0.5:
			out += Vector3(row[idx + col], row[idx + col + 1], row[idx + col + 2])
		idx += 10
	return out


func _finish() -> void:
	print("AB_WORST force=%s torque=%s application=%s" % [
		_sci(_worst_force), _sci(_worst_torque), _sci(_worst_position_application)])
	print("AB_WORST force_sum=%s torque_sum=%s" % [
		_sci(_worst_force_sum), _sci(_worst_torque_sum)])
	print("AB_WORST position=%s attitude=%s linear=%s angular=%s rpm=%s" % [
		_sci(_worst_position), _sci(_worst_attitude), _sci(_worst_linear),
		_sci(_worst_angular), _sci(_worst_rpm)])
	print("AB_ROWS %d" % _scenario_rows)
	if _report != null:
		_report.flush()
		_report.close()
		_report = null
	print("FORCE_OWNERSHIP_AB checks=%d fails=%d" % [_checks, _fails])
	print("FORCE_OWNERSHIP_AB_RESULT %s" % ("PASS" if _fails == 0 else "FAIL"))
	_finished = true


func _sci(v: float) -> String:
	return String.num_scientific(v)


func _check(name: String, cond: bool, detail: String) -> void:
	_checks += 1
	if not cond:
		_fails += 1
	print("%s %s -> %s" % [name, detail, "PASS" if cond else "FAIL"])






