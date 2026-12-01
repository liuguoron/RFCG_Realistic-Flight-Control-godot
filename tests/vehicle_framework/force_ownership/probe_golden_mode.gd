extends SceneTree

## Diagnostic probe: run the golden trajectory ONCE in a chosen force-application
## mode (and with or without the shadow recorder attached) and count the golden
## cells over tolerance.
##
## This isolates whether a divergence comes from the mode switch or from
## cross-pass interference inside the two-pass A/B test.
##
## Usage:
##   -s res://tests/vehicle_framework/force_ownership/probe_golden_mode.gd -- mode=acc shadow=1 test=pitch_dive_recovery

const Runner := preload("res://tests/vehicle_framework/golden/golden_runner.gd")
const GOLDEN_DIR := "res://tests/vehicle_framework/golden"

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

var _mode := "acc"
var _shadow := false
var _test := "pitch_dive_recovery"
var _runner: RefCounted
var _golden: Array = []
var _cols: Array = []
var _row := 0
var _cells: Array = []
var _worst: Dictionary = {}
var _rec: MH6ForceShadowRecorder
var _done := false


func _initialize() -> void:
	for a: String in OS.get_cmdline_user_args():
		if a.begins_with("mode="):
			_mode = a.trim_prefix("mode=")
		elif a.begins_with("shadow="):
			_shadow = a.trim_prefix("shadow=") == "1"
		elif a.begins_with("test="):
			_test = a.trim_prefix("test=")
	_load("%s/%s.csv" % [GOLDEN_DIR, _test])
	_runner = Runner.new()
	_runner.call("configure", _test, 60.0)
	var lvl: Node = _runner.call("create_level")
	var body: MMTHeliBody = lvl.get_node("MMTHeliBody") as MMTHeliBody
	body.force_application_mode = MMTHeliBody.ForceApplicationMode.ACCUMULATOR \
			if _mode == "acc" else MMTHeliBody.ForceApplicationMode.LEGACY_REFERENCE
	if _shadow:
		_rec = MH6ForceShadowRecorder.new()
		_rec.enabled = true
		body.force_shadow = _rec
		body.main_rotor.force_shadow = _rec
		body.tail_rotor.force_shadow = _rec
	root.add_child(lvl)
	print("PROBE_START mode=%s shadow=%s test=%s" % [_mode, str(_shadow), _test])


func _load(path: String) -> void:
	var text := FileAccess.get_file_as_string(path)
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
			continue
		var row := {}
		for i: int in parts.size():
			row[_cols[i]] = parts[i].to_float()
		_golden.append(row)


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	if _runner == null:
		return false
	var sample: Dictionary = _runner.call("step")
	if not sample.is_empty():
		_compare(sample)
	if bool(_runner.call("is_finished")):
		_done = true
		_report()
		return true
	return false


func _compare(s: Dictionary) -> void:
	if _row >= _golden.size():
		_row += 1
		return
	var want: Dictionary = _golden[_row]
	for c: String in _cols:
		if c == "frame" or c == "alt_ctl_mode":
			continue
		var tol: float = float(TOL.get(c, 0.0))
		var got := float(s.get(c, 0.0))
		var ref := float(want.get(c, 0.0))
		var d := absf(got - ref)
		_worst[c] = maxf(float(_worst.get(c, 0.0)), d)
		if d > tol:
			_cells.append({"row": _row, "col": c, "got": got, "want": ref, "diff": d, "tol": tol})
	_row += 1


func _report() -> void:
	var wc := ""
	var wv := 0.0
	for c: String in _worst:
		if float(_worst[c]) > wv:
			wv = float(_worst[c])
			wc = c
	var rows: Array = []
	for c: Dictionary in _cells:
		if not rows.has(int(c["row"])):
			rows.append(int(c["row"]))
	var cols: Array = []
	for c: Dictionary in _cells:
		if not cols.has(String(c["col"])):
			cols.append(String(c["col"]))
	cols.sort()
	print("PROBE_RESULT mode=%s shadow=%s rows=%d cells=%d worst_col=%s worst=%s rows_over=%d cols_over=%s" % [
		_mode, str(_shadow), _row, _cells.size(), wc, String.num(wv, 12), rows.size(), str(cols)])
	for i: int in mini(_cells.size(), 5):
		var c: Dictionary = _cells[i]
		print("  cell row=%d col=%s got=%s want=%s diff=%s" % [
			int(c["row"]), str(c["col"]), String.num(c["got"], 12),
			String.num(c["want"], 12), String.num(c["diff"], 12)])
	quit(0)
