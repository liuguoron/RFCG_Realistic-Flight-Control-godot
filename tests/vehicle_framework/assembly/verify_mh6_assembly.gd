extends SceneTree
## Phase 2D-06: the real MH-6 airframe assembled through the generic pipeline.
##
## This is the compatibility check, not a synthetic one: it loads the shipping
## level, lets MMTHeliBody build its assembly in _ready(), and asserts that the
## assembly reports READY while physics, force ownership and the control path
## keep doing exactly what they did before Phase 2D.

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const SETTLE_FRAMES := 8
const SAMPLE_FRAMES := 30

var _checks: int = 0
var _fails: int = 0
var _done: bool = false
var _frame: int = 0
var _level: Node = null
var _body: Node = null
var _dispatched_at_start: int = 0


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	_frame += 1
	if _frame == 1:
		_load_level()
		return false
	if _level == null:
		_finish()
		return true
	if _frame == SETTLE_FRAMES:
		_dispatched_at_start = int(_body.control_frames_dispatched)
	if _frame < SETTLE_FRAMES + SAMPLE_FRAMES:
		return false
	_evaluate()
	_finish()
	return true


func _load_level() -> void:
	var packed := load(LEVEL) as PackedScene
	if packed == null:
		_run("MH6_LEVEL_LOADS", false, "missing %s" % LEVEL)
		return
	_level = packed.instantiate()
	root.add_child(_level)
	_body = _level.find_child("MMTHeliBody", true, false)
	if _body == null:
		_run("MH6_BODY_FOUND", false, "MMTHeliBody not in level")
	else:
		_run("MH6_BODY_FOUND", true, "path=%s" % _body.get_path())


func _evaluate() -> void:
	var asm: VehicleAssembly = _body.assembly
	_run("MH6_ASSEMBLY_PRESENT", asm != null, "assembly=%s" % str(asm != null))
	if asm == null:
		return
	_run("MH6_ASSEMBLY_READY", asm.is_ready(), "state=%s codes=%s" % [
			asm.state_name(), str(asm.error_codes())])
	_run("MH6_ASSEMBLY_NO_ERRORS", not asm.has_errors(), "codes=%s" % str(asm.error_codes()))
	_run("MH6_ASSEMBLY_MODULE_COUNT", asm.module_count() == 4, "modules=%d" % asm.module_count())
	_run("MH6_ASSEMBLY_CREATED_NOTHING", asm.created_count == 0,
			"created=%d (all four slots are host nodes)" % asm.created_count)

	var ids: Array = [&"mh6.turboshaft", &"mh6.main_rotor", &"mh6.tail_rotor", &"mh6.input_filter"]
	var missing := 0
	for id: StringName in ids:
		if asm.module_node_of(id) == null:
			missing += 1
	_run("MH6_ASSEMBLY_ALL_SLOTS_BOUND", missing == 0, "missing=%d" % missing)
	_run("MH6_ASSEMBLY_SUPPORT_NODE", asm.support_nodes.has(&"mh6.transmission"),
			"support=%s" % str(asm.support_nodes.keys()))

	var anchors := 0
	for semantic: StringName in [VisualSemantics.ROTOR_MAIN_SPIN, VisualSemantics.ROTOR_TAIL_SPIN,
			VisualSemantics.ANCHOR_CAMERA_TARGET]:
		if asm.definition.visual_rig_map != null and asm.definition.visual_rig_map.has_binding(semantic):
			anchors += 1
	_run("MH6_ASSEMBLY_RIG_ANCHORS", anchors == 3, "anchors=%d" % anchors)

	var rig_errors := 0
	if asm.definition.visual_rig_map != null:
		for row: Dictionary in asm.definition.visual_rig_map.bind_all(_body):
			if String(row.get("severity", "")) == "ERROR":
				rig_errors += 1
	_run("MH6_ASSEMBLY_RIG_RESOLVES", rig_errors == 0, "errors=%d" % rig_errors)

	var bodies := _count_rigid_bodies(_level)
	_run("MH6_SINGLE_PHYSICS_BODY", bodies == 1, "rigid_bodies=%d" % bodies)

	_run("MH6_PHYSICS_PROFILE_UNTOUCHED", is_equal_approx(_body.mass, 1200.0),
			"mass=%s" % str(_body.mass))
	_run("MH6_FORCE_MODE_UNCHANGED", int(_body.force_application_mode) == 0,
			"force_application_mode=%d" % int(_body.force_application_mode))
	_run("MH6_CONTROL_MODE_ALLOCATOR", int(_body.control_path_mode) == 1,
			"control_path_mode=%d" % int(_body.control_path_mode))
	_run("MH6_CONTROL_NO_PATH_ERROR", String(_body.control_path_error) == "",
			"error=%s" % _body.control_path_error)
	_run("MH6_CONTROL_CONFIG_OK", _body.control_config_errors.is_empty(),
			"errors=%s" % str(_body.control_config_errors))
	var dispatched := int(_body.control_frames_dispatched) - _dispatched_at_start
	_run("MH6_CONTROL_STILL_DISPATCHING", dispatched >= SAMPLE_FRAMES - 2,
			"dispatched=%d over %d frames" % [dispatched, SAMPLE_FRAMES])
	_run("MH6_ASSEMBLY_REPORT_NOT_EMPTY", _body.assembly_report.size() > 0,
			"lines=%d" % _body.assembly_report.size())
	var error_lines := 0
	for line: String in _body.assembly_report:
		if line.begins_with("ERROR"):
			error_lines += 1
	_run("MH6_ASSEMBLY_REPORT_CLEAN", error_lines == 0, "error_lines=%d" % error_lines)


func _count_rigid_bodies(node: Node) -> int:
	var count := 1 if node is RigidBody3D else 0
	for child: Node in node.get_children():
		count += _count_rigid_bodies(child)
	return count


func _finish() -> void:
	if _level != null:
		_level.queue_free()
		_level = null
	print("")
	print("MH6_ASSEMBLY_SUMMARY checks=%d fails=%d -> %s" % [
			_checks, _fails, "PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)


func _run(name: String, ok: bool, detail: String = "") -> void:
	_checks += 1
	if ok:
		print("MA_%s PASS %s" % [name, detail])
	else:
		_fails += 1
		print("MA_%s FAIL %s" % [name, detail])
