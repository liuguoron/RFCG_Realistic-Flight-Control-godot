# res://tests/vehicle_framework/verify_script_integrity.gd
extends SceneTree

## Loads every GDScript in the MH-6 slice and reports the ones that do not
## compile. This is a cheap tripwire for broken resources left behind by a file
## move or a stale path: Godot only parses a script when something loads it, so
## a scene the regression suites never touch can carry a parse error unnoticed.
##
##   godot --headless --fixed-fps 60 -s res://tests/vehicle_framework/verify_script_integrity.gd

const ROOTS: Array[String] = ["res://vehicle", "res://tests", "res://misc"]

var _failed: Array[String] = []
var _total: int = 0


func _init() -> void:
	for root: String in ROOTS:
		_walk(root)
	print("SCRIPT_INTEGRITY files=%d fails=%d" % [_total, _failed.size()])
	for path: String in _failed:
		print("SCRIPT_INTEGRITY_FAIL %s" % path)
	if _failed.is_empty():
		print("SCRIPT_INTEGRITY_RESULT PASS")
	else:
		print("SCRIPT_INTEGRITY_RESULT FAIL")
	quit(0 if _failed.is_empty() else 1)


func _walk(dir_path: String) -> void:
	var dir: DirAccess = DirAccess.open(dir_path)
	if dir == null:
		return
	dir.list_dir_begin()
	var entry: String = dir.get_next()
	while entry != "":
		if entry.begins_with("."):
			entry = dir.get_next()
			continue
		var full: String = dir_path.path_join(entry)
		if dir.current_is_dir():
			_walk(full)
		elif entry.ends_with(".gd"):
			_total += 1
			if load(full) == null:
				_failed.append(full)
		entry = dir.get_next()
	dir.list_dir_end()
