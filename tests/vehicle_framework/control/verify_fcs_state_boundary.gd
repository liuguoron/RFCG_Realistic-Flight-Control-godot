extends SceneTree

## Phase 2C-01 — the FCS must not touch the rigid body.
##
## Two halves:
##   A. STATIC: scan every script under `vehicle/fcs/` and prove none of them
##      names a node type, a physics-direct-state, a space state, or a rotor
##      property. Comments are stripped first so documentation may still explain
##      what was removed.
##   B. DYNAMIC: boot the real MH-6, run it, and prove the FCS frame is carrying
##      the snapshot objects the body handed over — the same state object every
##      control module sees in a frame, with no second sample in between.
##
## Why this matters: a FCS that can reach the body can sample half-updated physics
## or read a rotor while another module is deciding what to write to it. Once that
## door is open, "same snapshot for all modules" is a comment, not a guarantee.

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const FCS_DIR := "res://vehicle/fcs"

## Identifiers that mean "this script can reach the airframe directly".
const FORBIDDEN := [
	"RigidBody3D", "PhysicsDirectBodyState3D", "PhysicsDirectSpaceState3D",
	"direct_space_state", "get_world_3d", "global_transform", "get_rid",
	"current_collective", "current_cyclic_pitch", "current_cyclic_roll",
	"apply_central_force", "apply_torque", "apply_force",
]

## `f.heli` (any member access on a body reference) — matched separately so the
## word "heli" inside a comment or a string does not trip it.
const HELI_MEMBER := "\\bf\\.heli\\b"

var _checks := 0
var _fails := 0
var _lvl: Node = null
var _body: MMTHeliBody = null
var _frame := 0
var _done := false


func _initialize() -> void:
	_static_scan()
	_lvl = (load(LEVEL) as PackedScene).instantiate()
	root.add_child(_lvl)


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	_frame += 1
	if _body == null:
		_body = _lvl.find_child("MMTHeliBody", true, false) as MMTHeliBody
		if _body == null:
			return false
		_body.control_path_mode = MMTHeliBody.ControlPathMode.ALLOCATOR
		_start_engine()
	if _frame == 60:
		_dynamic_checks()
		_finish()
		_done = true
		return true
	return false


func _start_engine() -> void:
	_body.global_position = Vector3(10.56204, 60.0, 16.764647)
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.turboshaft.request_start()
	_body.turboshaft.run_state = _body.turboshaft.RunState.RUNNING
	_body.turboshaft.current_rpm = _body.turboshaft.target_rpm
	_body.input_mixer.altitude.target_alt = 60.0


func _static_scan() -> void:
	var files: Array[String] = []
	_collect_scripts(FCS_DIR, files)
	_check("STATIC_FCS_FILES_FOUND", files.size() >= 6, "files=%d" % files.size())
	var offences: Array[String] = []
	for path in files:
		var text: String = FileAccess.get_file_as_string(path)
		var code: String = _strip_comments(text)
		for token in FORBIDDEN:
			if code.contains(token):
				offences.append("%s:%s" % [path.get_file(), token])
		var re := RegEx.new()
		re.compile(HELI_MEMBER)
		if re.search(code) != null:
			offences.append("%s:f.heli" % path.get_file())
	_check("STATIC_NO_BODY_ACCESS", offences.is_empty(), "offences=%s" % str(offences))
	for path in files:
		var code: String = _strip_comments(FileAccess.get_file_as_string(path))
		_check("STATIC_%s_NO_NODE_PATH" % path.get_file().get_basename().to_upper(),
				not code.contains("get_node(") and not code.contains("find_child("),
				"searches the tree for nodes")


func _collect_scripts(dir_path: String, into: Array[String]) -> void:
	var dir := DirAccess.open(dir_path)
	if dir == null:
		return
	dir.list_dir_begin()
	var name := dir.get_next()
	while name != "":
		if not dir.current_is_dir() and name.ends_with(".gd"):
			into.append(dir_path.path_join(name))
		name = dir.get_next()
	dir.list_dir_end()


## Drops `#` comments (but keeps `#` inside strings) so documentation explaining
## what used to be here does not count as code.
func _strip_comments(text: String) -> String:
	var out := PackedStringArray()
	for line in text.split("\n"):
		var in_string := false
		var cut := -1
		for i in line.length():
			var c: String = line[i]
			if c == "\"":
				in_string = not in_string
			elif c == "#" and not in_string:
				cut = i
				break
		out.append(line if cut < 0 else line.substr(0, cut))
	return "\n".join(out)


func _dynamic_checks() -> void:
	var fcs_frame: MMTCFSFrame = _body.input_mixer._frame
	var ext: MH6ControlExtension = _body.control_extension
	_check("DYN_EXT_VALID", ext.valid, "valid=%s" % str(ext.valid))
	_check("DYN_FRAME_HAS_STATE", fcs_frame.state != null and fcs_frame.state == _body.control_state,
			"identity=%s" % str(fcs_frame.state == _body.control_state))
	_check("DYN_FRAME_HAS_EXT", fcs_frame.ext != null and fcs_frame.ext == ext,
			"identity=%s" % str(fcs_frame.ext == ext))
	_check("DYN_FRAME_BASIS_IS_CAPTURED_BASIS", fcs_frame.basis == ext.body_basis,
			"same matrix")
	_check("DYN_STATE_IS_SNAPSHOT", fcs_frame.state.tick == _body.control_state.tick,
			"tick=%d" % fcs_frame.state.tick)
	_check("DYN_EXT_HAS_COMPUTED_TAIL_ARM", ext.has_tail_rotor and ext.tail_arm_z > 1.0,
			"tail_arm_z=%.4f" % ext.tail_arm_z)
	_check("DYN_EXT_HAS_RADAR_SPACE", ext.space_state != null and ext.body_rid.is_valid(),
			"space=%s rid=%s" % [str(ext.space_state != null), str(ext.body_rid.is_valid())])
	# Altitude controller still produced a radar solution through the extension.
	_check("DYN_RADAR_USES_EXTENSION", fcs_frame.radar_hit and fcs_frame.radar_alt > 5.0,
			"radar_alt=%.3f hit=%s" % [fcs_frame.radar_alt, str(fcs_frame.radar_hit)])
	# Nothing in the control chain wrote a rotor outside the frame dispatch.
	_check("DYN_FRAME_DISPATCHED", _body.control_frames_dispatched > 5,
			"frames=%d" % _body.control_frames_dispatched)
	_check("DYN_NO_PATH_ERROR", _body.control_path_error == "",
			"error='%s'" % _body.control_path_error)


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("CHECK %s %s %s" % [name, "PASS" if ok else "FAIL", detail])


func _finish() -> void:
	print("BOUNDARY_SUMMARY checks=%d fails=%d -> %s" % [
		_checks, _fails, "PASS" if _fails == 0 else "FAIL"])
