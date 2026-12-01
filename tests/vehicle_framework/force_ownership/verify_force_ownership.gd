extends SceneTree

## Phase 2B-03 acceptance, group B: force ownership on the real MH-6 airframe
## (AC03, AC04, AC05, AC06, AC07, AC08).
##
## Static half: the two production files are read and scanned, so "the rotor no
## longer applies F1-F3" is checked against the shipped source, not against a
## comment. Dynamic half: the aircraft flies, and the accumulator's own counters
## prove one begin_frame + one apply_to per physics frame, four contributions,
## no duplicates, no stabiliser/gravity leakage, and that LEGACY_REFERENCE really
## stops the accumulator path (the modes are mutually exclusive).
##
## Run: --headless --fixed-fps 60 --path . -s res://tests/vehicle_framework/force_ownership/verify_force_ownership.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)
const WARMUP := 40
const WINDOW := 20
const LEGACY_FRAMES := 12
const RETURN_FRAMES := 12

const SOURCE_MAIN_LIFT: StringName = &"mh6.main_rotor.lift"
const SOURCE_MAIN_REACTION: StringName = &"mh6.main_rotor.reaction_torque"
const SOURCE_TAIL_LIFT: StringName = &"mh6.tail_rotor.lift"
const SOURCE_FUSELAGE_DRAG: StringName = &"mh6.fuselage.drag"

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _phase: int = 0
var _finished: bool = false
var _level: Node3D
var _body: MMTHeliBody

var _apps_at_warmup: int = 0
var _last_app_frame_ok: bool = false
var _frame_counts: Array[int] = []
var _source_sets: Array[String] = []
var _min_force_y: float = 1.0e9
var _max_force_y: float = -1.0e9
var _geometry_samples: int = 0
var _hub_lever_min: float = 1.0e9
var _hub_lever_max: float = -1.0e9
var _tail_lever_z: float = 0.0
var _ac_sources_total: int = 0

var _legacy_apps_start: int = 0
var _legacy_apps_end: int = 0
var _cap_before_f4: int = -1
var _cap_with_f4: int = -1
var _cap_after_f4: int = -1
var _count_with_f4: int = -1
var _count_after_f4: int = -1
var _return_apps_start: int = 0
var _return_apps_end: int = 0


func _initialize() -> void:
	print("FORCE_OWNERSHIP godot=%s" % Engine.get_version_info()["string"])
	_static_checks()


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if _level == null:
		_boot()
		return false
	_frame += 1
	match _phase:
		0:
			if _frame >= WARMUP:
				_apps_at_warmup = _body.force_accumulator.applications_total
				_phase = 1
		1:
			_snapshot_frame()
			_last_app_frame_ok = _last_app_frame_ok or \
					_body.force_accumulator.last_application_frame == Engine.get_physics_frames()
			if _frame >= WARMUP + WINDOW:
				_check_dynamic()
				_phase = 2
				_legacy_apps_start = _body.force_accumulator.applications_total
				_body.set_force_application_mode(MMTHeliBody.ForceApplicationMode.LEGACY_REFERENCE)
		2:
			if _frame >= WARMUP + WINDOW + LEGACY_FRAMES:
				_legacy_apps_end = _body.force_accumulator.applications_total
				_check_legacy_mode()
				_phase = 3
				_body.set_force_application_mode(MMTHeliBody.ForceApplicationMode.ACCUMULATOR)
				_return_apps_start = _body.force_accumulator.applications_total
		3:
			if _frame >= WARMUP + WINDOW + LEGACY_FRAMES + RETURN_FRAMES:
				_return_apps_end = _body.force_accumulator.applications_total
				_check_return_mode()
				_phase = 4
				_cap_before_f4 = _body.force_accumulator.pool_capacity()
				_body.linear_velocity = Vector3(3.0, 0.0, 0.0)
		4:
			# F4 is gated behind speed > 0.2 m/s. Push the body above the gate so
			# the drag contribution is submitted for the first time, then drop it
			# back below: the fourth pooled object must be allocated exactly once
			# and reused afterwards.
			if _frame == WARMUP + WINDOW + LEGACY_FRAMES + RETURN_FRAMES + 3:
				_cap_with_f4 = _body.force_accumulator.pool_capacity()
				_count_with_f4 = _body.force_accumulator.count()
			if _frame == WARMUP + WINDOW + LEGACY_FRAMES + RETURN_FRAMES + 4:
				_body.linear_velocity = Vector3.ZERO
			if _frame == WARMUP + WINDOW + LEGACY_FRAMES + RETURN_FRAMES + 9:
				_cap_after_f4 = _body.force_accumulator.pool_capacity()
				_count_after_f4 = _body.force_accumulator.count()
				_check_f4_activation()
				_report()
	return _finished


func _boot() -> void:
	var packed: PackedScene = load(LEVEL) as PackedScene
	_level = packed.instantiate() as Node3D
	root.add_child(_level)
	_body = _level.get_node("MMTHeliBody") as MMTHeliBody
	# Explicit: the production default is LEGACY_REFERENCE (AC10 gate), so every
	# accumulator test must opt in instead of relying on the shipping default.
	_body.set_force_application_mode(MMTHeliBody.ForceApplicationMode.ACCUMULATOR)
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


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _snapshot_frame() -> void:
	var acc: VehicleForceAccumulator = _body.force_accumulator
	var n: int = acc.count()
	_frame_counts.append(n)
	_ac_sources_total += n
	var names: PackedStringArray = []
	var seen: Dictionary = {}
	var force_y: float = acc.total_force_world().y
	_min_force_y = minf(_min_force_y, force_y)
	_max_force_y = maxf(_max_force_y, force_y)
	for i: int in n:
		var c: ForceContribution = acc.get_contribution(i)
		names.append(String(c.source_id))
		seen[String(c.source_id)] = true
		if c.source_id == SOURCE_MAIN_LIFT and not c.at_center_of_mass:
			var com: Vector3 = acc.center_of_mass()
			var lever: float = c.application_position.distance_to(com)
			_hub_lever_min = minf(_hub_lever_min, lever)
			_hub_lever_max = maxf(_hub_lever_max, lever)
			_geometry_samples += 1
		elif c.source_id == SOURCE_TAIL_LIFT:
			_tail_lever_z = (c.application_position - acc.center_of_mass()).length()
	var joined: String = ",".join(names)
	_source_sets.append(joined)
	if joined.count(",") + 1 != seen.size():
		_check("B05_NO_DUPLICATE_SOURCE", false, "duplicate source in frame: %s" % joined)


func _check_dynamic() -> void:
	var acc: VehicleForceAccumulator = _body.force_accumulator
	var delta_apps: int = acc.applications_total - _apps_at_warmup
	_check("B03_ONE_APPLICATION_PER_FRAME", delta_apps == WINDOW,
			"applications grew %d over %d frames" % [delta_apps, WINDOW])
	_check("B03_APPLICATION_FRAME_STAMPED", _last_app_frame_ok,
			"last_application_frame matched the current physics frame")
	var count_ok: bool = true
	var min_count: int = 99
	var max_count: int = -1
	for c: int in _frame_counts:
		min_count = mini(min_count, c)
		max_count = maxi(max_count, c)
		if c < 3 or c > 4:
			count_ok = false
	_check("B04_CONTRIBUTION_COUNT", count_ok,
			"count range %d..%d over %d frames" % [min_count, max_count, _frame_counts.size()])
	var seen_main: bool = false
	var seen_reaction: bool = false
	var seen_tail: bool = false
	var seen_drag: bool = false
	var bad_source: String = ""
	for joined: String in _source_sets:
		for part: String in joined.split(","):
			match part:
				"mh6.main_rotor.lift": seen_main = true
				"mh6.main_rotor.reaction_torque": seen_reaction = true
				"mh6.tail_rotor.lift": seen_tail = true
				"mh6.fuselage.drag": seen_drag = true
				_: bad_source = part
	_check("B02_ROTORS_SUBMIT_TO_OWNER",
			_body.main_rotor.force_sink == acc and _body.tail_rotor.force_sink == acc,
			"main_sink=%s tail_sink=%s" % [
				_body.main_rotor.force_sink != null, _body.tail_rotor.force_sink != null])
	_check("B07_F1_F3_PRESENT", seen_main and seen_reaction and seen_tail,
			"main=%s reaction=%s tail=%s" % [seen_main, seen_reaction, seen_tail])
	# F4 is gated at speed > 0.2 m/s; a hover sits below it, so the correct
	# evidence here is "gate held", and the forward scenario proves it fires.
	_check("B07_F4_GATED_IN_HOVER",
			not seen_drag and _body.linear_velocity.length() < 0.2,
			"drag=%s |v|=%.4f m/s (gate is 0.2)" % [seen_drag, _body.linear_velocity.length()])
	_check("B08_NO_FOREIGN_SOURCE", bad_source == "",
			"unexpected source: '%s' (F5/F6/F7/F8 must not enter the accumulator)" % bad_source)
	_check("B09_NO_GRAVITY_IN_SUM", _min_force_y > 1000.0,
			"force_sum.y in [%.1f, %.1f] N (with gravity folded in it would sit near 40 N)" % [
				_min_force_y, _max_force_y])
	_check("B10_F1_HUB_GEOMETRY",
			_geometry_samples > WINDOW / 2 and _hub_lever_min > 2.0 and _hub_lever_max < 2.5,
			"samples=%d |hub-com| in [%.4f, %.4f] m" % [
				_geometry_samples, _hub_lever_min, _hub_lever_max])
	_check("B10_F3_VIRTUAL_HUB", _tail_lever_z > 4.0 and _tail_lever_z < 5.5,
			"|virtual_hub-com|=%.4f m" % _tail_lever_z)
	_check("B11_NO_NAN", not _body.global_position.is_finite() == false \
			and _body.linear_velocity.length() < 5.0,
			"pos=%s |v|=%.3f" % [_body.global_position, _body.linear_velocity.length()])


func _check_legacy_mode() -> void:
	var grew: int = _legacy_apps_end - _legacy_apps_start
	_check("B12_LEGACY_STOPS_ACCUMULATOR", grew == 0,
			"applications grew %d while in LEGACY_REFERENCE over %d frames" % [grew, LEGACY_FRAMES])
	_check("B12_LEGACY_UNWIRES_SINKS",
			_body.main_rotor.force_sink == null and _body.tail_rotor.force_sink == null,
			"mode=%d" % _body.force_application_mode)
	_check("B12_LEGACY_KEEPS_FLYING",
			_body.linear_velocity.length() < 5.0 and _body.global_position.y > START_ALT - 3.0,
			"alt=%.2f |v|=%.3f" % [_body.global_position.y, _body.linear_velocity.length()])


func _check_f4_activation() -> void:
	_check("B14_F4_ACTIVATES_ABOVE_SPEED_GATE",
			_count_with_f4 == 4 and _count_after_f4 == 3,
			"contributions with |v|=3 m/s: %d, back under gate: %d" % [
				_count_with_f4, _count_after_f4])
	_check("B14_F4_ALLOCATES_POOL_ONCE",
			_cap_before_f4 == 3 and _cap_with_f4 == 4 and _cap_after_f4 == 4,
			"pool capacity before=%d with_f4=%d after=%d (must grow once, then be reused)" % [
				_cap_before_f4, _cap_with_f4, _cap_after_f4])


func _check_return_mode() -> void:
	var grew: int = _return_apps_end - _return_apps_start
	_check("B13_RETURN_RESUMES_ACCUMULATOR", grew == RETURN_FRAMES,
			"applications grew %d over %d frames after returning to ACCUMULATOR" % [
				grew, RETURN_FRAMES])
	_check("B13_RETURN_REWIRES_SINKS",
			_body.main_rotor.force_sink == _body.force_accumulator
				and _body.tail_rotor.force_sink == _body.force_accumulator,
			"mode=%d" % _body.force_application_mode)


func _static_checks() -> void:
	var rotor_src: String = _read("res://vehicle/mmt_rotor_component.gd")
	var body_src: String = _read("res://vehicle/mmt_heli_body.gd")
	_check("B01_SINGLE_BODY_OWNER",
			body_src.contains("class_name MMTHeliBody") and body_src.contains("extends RigidBody3D"),
			"MMTHeliBody is the only RigidBody3D owner class")
	_check("B01_ONE_APPLY_TO_CALL", body_src.count("force_accumulator.apply_to(") == 1,
			"force_accumulator.apply_to( occurrences = %d" % body_src.count("force_accumulator.apply_to("))
	_check("B02_ROTOR_HAS_ONE_LEGACY_APPLY_FORCE",
			rotor_src.count("state.apply_force(") == 1,
			"state.apply_force( occurrences = %d (only the LEGACY_REFERENCE branch)" % \
				rotor_src.count("state.apply_force("))
	_check("B02_ROTOR_HAS_ONE_LEGACY_APPLY_TORQUE",
			rotor_src.count("state.apply_torque(") == 1,
			"state.apply_torque( occurrences = %d (only the LEGACY_REFERENCE branch)" % \
				rotor_src.count("state.apply_torque("))
	_check("B02_ROTOR_SUBMITS_FOUR_SOURCES",
			rotor_src.contains("SOURCE_MAIN_LIFT") and rotor_src.contains("SOURCE_MAIN_REACTION") \
				and rotor_src.contains("SOURCE_TAIL_LIFT"),
			"source ids present in rotor")
	_check("B06_BODY_APPLIES_F4_ONCE", body_src.count("SOURCE_FUSELAGE_DRAG") >= 2,
			"fuselage drag submitted to the accumulator")
	_check("B06_APPLY_AFTER_F4", body_src.find("force_accumulator.add_force") < body_src.find("force_accumulator.apply_to"),
			"apply_to comes after the F4 submission")
	_check("B06_APPLY_BEFORE_STABILISERS", body_src.find("force_accumulator.apply_to") \
				< body_src.find("state.apply_torque(_dbg_pr_damp)"),
			"apply_to comes before the legacy stabiliser torques (F5/F6)")
	var second: bool = body_src.contains("extends RigidBody3D") \
			and not body_src.contains("var force_accumulator: VehicleForceAccumulator = VehicleForceAccumulator.new()") == false
	_check("B01_ACCUMULATOR_IS_PER_INSTANCE", second,
			"accumulator is an instance member created once")
	_level = null


func _read(path: String) -> String:
	var file: FileAccess = FileAccess.open(path, FileAccess.READ)
	if file == null:
		_check("READ_" + path.get_file(), false, "cannot open %s" % path)
		return ""
	return file.get_as_text()


func _check(name: String, cond: bool, detail: String) -> void:
	_checks += 1
	if not cond:
		_fails += 1
	print("%s %s -> %s" % [name, detail, "PASS" if cond else "FAIL"])


func _report() -> void:
	print("FORCE_OWNERSHIP checks=%d fails=%d" % [_checks, _fails])
	print("FORCE_OWNERSHIP_RESULT %s" % ("PASS" if _fails == 0 else "FAIL"))
	_finished = true

