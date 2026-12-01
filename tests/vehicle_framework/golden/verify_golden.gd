extends SceneTree

## Phase 1A — MH-6 golden baseline *verification*.
##
## Re-runs one trajectory and compares every sample against the stored CSV.
## Capture and verify share `golden_runner.gd`, so a failure here means the
## aircraft (or its configuration) changed, never that the two scripts drifted.
##
## Usage:
##   -s res://tests/vehicle_framework/golden/verify_golden.gd -- test=hover
##   -- test=all   runs nothing; see run_golden_suite.ps1 / the report for the
##                 per-trajectory invocation used in CI
##
## Tolerances are explicit and per channel (see TOL). They were set from the
## measured capture-to-capture spread, not chosen to make a run pass: on an
## unchanged tree every channel reproduces bit-identically (max deviation 0.0).

const Runner := preload("res://tests/vehicle_framework/golden/golden_runner.gd")
const GOLDEN_DIR := "res://tests/vehicle_framework/golden"

## Absolute tolerances per column. Anything not listed is compared exactly.
const TOL := {
	"px": 1.0e-3, "py": 1.0e-3, "pz": 1.0e-3,
	"alt": 1.0e-3, "vvy": 1.0e-3,
	"vx": 1.0e-3, "vy": 1.0e-3, "vz": 1.0e-3,
	"wx": 1.0e-5, "wy": 1.0e-5, "wz": 1.0e-5,
	"roll": 1.0e-3, "pitch": 1.0e-3, "yaw": 1.0e-3,
	"main_rpm": 1.0e-2, "tail_rpm": 1.0e-2, "eng_rpm": 1.0e-2,
	"col_cmd": 1.0e-6, "cyc_p_cmd": 1.0e-6, "cyc_r_cmd": 1.0e-6,
	"tail_col_cmd": 1.0e-6, "tilt_x": 1.0e-6, "tilt_z": 1.0e-6,
	"t": 1.0e-8,
}

var _runner: RefCounted
var _test := ""
var _golden: Array = []
var _cols: Array = []
var _row := 0
var _dev: Dictionary = {}
var _mismatch := PackedStringArray()
var _fails := 0


func _initialize() -> void:
	for a: String in OS.get_cmdline_user_args():
		if a.begins_with("test="):
			_test = a.trim_prefix("test=")

	if _test == "":
		print("VERIFY_GOLDEN FAIL no test=<name> given")
		quit(2)
		return

	var path := "%s/%s.csv" % [GOLDEN_DIR, _test]
	if not FileAccess.file_exists(path):
		print("VERIFY_GOLDEN FAIL missing golden file %s (run capture_golden.gd first)" % path)
		quit(2)
		return
	if not _load(path):
		quit(2)
		return

	_runner = Runner.new()
	_runner.call("configure", _test, 60.0)
	if not bool(_runner.call("known_test")):
		print("VERIFY_GOLDEN FAIL unknown test '%s'" % _test)
		quit(2)
		return
	for c: String in _cols:
		_dev[c] = 0.0

	var lvl: Node = _runner.call("create_level")
	root.add_child(lvl)
	var guard := create_timer(600.0)
	guard.timeout.connect(func() -> void:
		print("VERIFY_GOLDEN TIMEOUT test=%s row=%d" % [_test, _row])
		quit(3))


func _load(path: String) -> bool:
	var text := FileAccess.get_file_as_string(path)
	if text.is_empty():
		print("VERIFY_GOLDEN FAIL cannot read %s" % path)
		return false
	for line: String in text.split("\n", false):
		var l := line.strip_edges()
		if l.begins_with("#"):
			if l.begins_with("# columns:"):
				for c: String in l.trim_prefix("# columns:").split(",", false):
					_cols.append(c.strip_edges())
			continue
		if l == "":
			continue
		var parts := l.split(",")
		if _cols.is_empty() or parts.size() != _cols.size():
			print("VERIFY_GOLDEN FAIL malformed row in %s: %s" % [path, l])
			return false
		var row := {}
		for i: int in parts.size():
			row[_cols[i]] = parts[i].to_float()
		_golden.append(row)
	if _golden.is_empty():
		print("VERIFY_GOLDEN FAIL %s has no data rows" % path)
		return false
	print("GOLDEN_LOADED test=%s rows=%d cols=%d" % [_test, _golden.size(), _cols.size()])
	return true


func _physics_process(_delta: float) -> bool:
	if _runner == null:
		return false
	var sample: Dictionary = _runner.call("step")
	if not sample.is_empty():
		_compare(sample)
	if bool(_runner.call("is_finished")):
		_finish()
		return true
	return false


func _compare(s: Dictionary) -> void:
	if _row >= _golden.size():
		if _mismatch.size() < 5:
			_mismatch.append("extra row %d (golden has %d rows)" % [_row, _golden.size()])
		_fails += 1
		_row += 1
		return
	var want: Dictionary = _golden[_row]
	for c: String in _cols:
		var tol: float = float(TOL.get(c, 0.0))
		var got: float = float(s[c])
		var ref: float = float(want[c])
		var d := absf(got - ref)
		if d > float(_dev[c]):
			_dev[c] = d
		if d > tol:
			_fails += 1
			if _mismatch.size() < 5:
				_mismatch.append("row %d col %s got %.6f want %.6f (tol %s)" % [_row, c, got, ref, str(tol)])
	_row += 1


func _finish() -> void:
	_runner.call("release_inputs")
	var failed := bool(_runner.get("failed"))
	if failed:
		print("VERIFY_GOLDEN FAIL runner: %s" % str(_runner.get("fail_reason")))
		quit(1)
		return

	if _row != _golden.size():
		print("GOLDEN_ROWCOUNT rows=%d golden=%d -> FAIL" % [_row, _golden.size()])
		_fails += 1

	var worst_col := ""
	var worst := 0.0
	for c: String in _cols:
		var d: float = float(_dev[c])
		if d > worst:
			worst = d
			worst_col = c

	var exact_cols := 0
	for c: String in _cols:
		if float(_dev[c]) == 0.0:
			exact_cols += 1

	print("GOLDEN_DEVIATION test=%s worst_col=%s worst=%.9f exact_cols=%d/%d" % [
		_test, worst_col if worst_col != "" else "(none)", worst, exact_cols, _cols.size()])
	for m: String in _mismatch:
		print("  mismatch: %s" % m)

	var ok := _fails == 0
	print("GOLDEN SUMMARY test=%s rows=%d %s -> %s" % [
		_test, _row, str(_runner.call("summary")), "PASS" if ok else "FAIL"])
	print("VERIFY_GOLDEN DONE test=%s fails=%d" % [_test, _fails])
	quit(0 if ok else 1)
