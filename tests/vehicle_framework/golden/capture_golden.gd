extends SceneTree

## Phase 1A — MH-6 golden baseline *capture*.
##
## Writes one CSV per trajectory into res://tests/vehicle_framework/golden/.
## Never overwrites silently: pass `--force` to replace an existing file.
##
## Usage (one trajectory per process, fixed 60 Hz physics):
##   -s res://tests/vehicle_framework/golden/capture_golden.gd -- test=hover
##   -s ... -- test=attitude_step
##   -s ... -- test=yaw_response
##   -s ... -- test=pitch_dive_recovery
##
## Optional: -- git=<rev>   recorded in the file header
##           -- force      overwrite an existing baseline file
##           -- fps=60     physics tick rate (default 60)
##
## The header lines start with '#' and are skipped by verify_golden.gd.

const Runner := preload("res://tests/vehicle_framework/golden/golden_runner.gd")
const OUT_DIR := "res://tests/vehicle_framework/golden"

var _runner: RefCounted
var _file: FileAccess
var _rows := 0
var _report := {}

var _test := ""
var _fps := 60.0
var _git := "unknown"
var _force := false


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	for a: String in args:
		if a.begins_with("test="):
			_test = a.trim_prefix("test=")
		elif a.begins_with("fps="):
			_fps = float(a.trim_prefix("fps="))
		elif a.begins_with("git="):
			_git = a.trim_prefix("git=")
		elif a == "force":
			_force = true

	_runner = Runner.new()
	_runner.call("configure", _test, _fps)
	if not bool(_runner.call("known_test")):
		print("CAPTURE FAIL unknown test '%s' (known: hover, attitude_step, yaw_response, pitch_dive_recovery)" % _test)
		quit(2)
		return

	var path := "%s/%s.csv" % [OUT_DIR, _test]
	if FileAccess.file_exists(path) and not _force:
		print("CAPTURE SKIP %s already exists (use --force to overwrite)" % path)
		quit(2)
		return

	DirAccess.make_dir_recursive_absolute(ProjectSettings.globalize_path(OUT_DIR))
	_file = FileAccess.open(path, FileAccess.WRITE)
	if _file == null:
		print("CAPTURE FAIL cannot write %s (err %d)" % [path, FileAccess.get_open_error()])
		quit(2)
		return

	var lvl: Node = _runner.call("create_level")
	root.add_child(lvl)

	_write_header(path)
	var guard := create_timer(600.0)
	guard.timeout.connect(func() -> void:
		print("CAPTURE TIMEOUT test=%s rows=%d" % [_test, _rows])
		_file.close()
		quit(3))


func _write_header(path: String) -> void:
	var v := Engine.get_version_info()
	_file.store_line("# MH-6 golden baseline trajectory (Phase 1A)")
	_file.store_line("# test=%s" % _test)
	_file.store_line("# file=%s" % path)
	_file.store_line("# godot=%s" % str(v["string"]))
	_file.store_line("# git=%s" % _git)
	_file.store_line("# scene=res://levels/mh6_little_bird_demo.tscn")
	_file.store_line("# physics_ticks_per_second=%d" % Engine.physics_ticks_per_second)
	_file.store_line("# capture_fps=%s" % _fmt(_fps))
	_file.store_line("# start_pos=%s alt=%s" % [str(_runner.get("start_pos")), _fmt(float(_runner.get("start_alt")))])
	_file.store_line("# engine=forced request_start + run_state=2")
	_file.store_line("# input=%s" % _input_line())
	_file.store_line("# settle=%s" % _settle_line())
	_file.store_line("# alt_ctl_mode=altitude controller internal mode (2=ALT_HOLD); it does NOT describe the collective input path")
	_file.store_line("# units: pos=m, vel=m/s, ang_vel=rad/s, angles=deg, rpm=rpm, collective=0..1, tilt=rad")
	_file.store_line("# axes: world frame, +Y up, -Z forward; roll/pitch/yaw are world-frame euler of the airframe basis")
	_file.store_line("# columns: %s" % ",".join(_runner.get("columns")))
	_file.flush()


## Per-test input description. A single generic line would be wrong for
## hover_direct, which flies the player-default DIRECT collective (Phase 1.1.1).
func _input_line() -> String:
	if bool(_runner.get("direct_collective")):
		return "DIRECT collective (mouse scheme, mouse_uses_direct_collective=true); no altitude loop; scripted trim pilot (cascaded P/P, deadband 0.35 m / 0.05 m/s)"
	return "ALT_HOLD collective (mouse_uses_direct_collective=false); altitude.target_alt=start altitude"


## Per-test settle criteria, mirroring the runner's own _settle_conditions_met().
func _settle_line() -> String:
	if bool(_runner.get("direct_collective")):
		return "|vy|<0.3, |alt-start|<3, main_rpm>0.9*reference (alt_ctl_mode NOT required in DIRECT)"
	return "alt_ctl_mode=ALT_HOLD(2), |vy|<0.3, |alt-start|<3, main_rpm>0.9*reference"


func _fmt(v: float) -> String:
	return "%.6f" % v


func _physics_process(_delta: float) -> bool:
	if _runner == null:
		return false
	var sample: Dictionary = _runner.call("step")
	if not sample.is_empty():
		_write_row(sample)

	if bool(_runner.call("is_finished")):
		_finish()
		return true
	return false


func _write_row(s: Dictionary) -> void:
	var cols: Array = _runner.get("columns")
	var parts := PackedStringArray()
	for c: String in cols:
		var key := c
		if key == "alt_ctl_mode":
			parts.append(str(int(s[key])))
		elif key == "frame":
			parts.append(str(int(s[key])))
		else:
			parts.append("%.9f" % float(s[key]))
	_file.store_line(",".join(parts))
	_rows += 1
	if _rows % 100 == 0:
		_file.flush()


func _finish() -> void:
	_runner.call("release_inputs")
	if _file != null:
		_file.flush()
		_file.close()
		_file = null
	if bool(_runner.get("failed")):
		print("CAPTURE FAIL test=%s reason=%s" % [_test, str(_runner.get("fail_reason"))])
		quit(1)
		return
	print("CAPTURE OK test=%s rows=%d %s" % [_test, _rows, str(_runner.call("summary"))])
	quit(0)
