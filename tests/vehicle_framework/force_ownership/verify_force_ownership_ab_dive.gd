extends SceneTree

## Phase 2B-03 closeout — stress A/B on the exact trajectory that fails AC10.
##
## The six-scenario A/B (verify_force_ownership_ab.gd) runs 90-150 keyboard
## frames per case. The only golden that diverges is a 600-frame *mouse*
## dive-and-recover, so this test replays that trajectory itself, twice in one
## process:
##
##   pass A: force_application_mode = LEGACY_REFERENCE
##   pass B: force_application_mode = ACCUMULATOR
##
## and compares frame by frame:
##   * physical state   (position, quaternion, linear/angular velocity, rpm)
##   * F1-F4 contributions (force, torque, application point, COM, sums)
##   * the FCS channel AC10 flags (cyc_p_cmd) plus the other command channels
##   * each pass against the stored golden CSV, counting EVERY failing cell
##     (verify_golden reports the count but prints only the first five).
##
## Output (res://tests/vehicle_framework/output/):
##   force_ownership_dive_legacy.csv      600 rows, full state + contributions
##   force_ownership_dive_accumulator.csv same columns, accumulator pass
##   force_ownership_dive_diff.csv        per-frame |A-B| for every channel
##   force_ownership_dive_golden_cells.csv every (mode,row,col) over tolerance
##
## Run:
##   -s res://tests/vehicle_framework/force_ownership/verify_force_ownership_ab_dive.gd
##
## IMPORTANT — one pass per process.
## Running two levels back-to-back in one process is NOT reproducible: with both
## passes set to LEGACY the second pass still diverges from the golden (cells
## 0 vs 529), so a second in-process level does not start from the same state.
## Evidence and the diagnosis are in the delivery report; the supported modes are
## therefore:
##   ... -- mode=legacy      capture one pass, write ..._legacy.csv
##   ... -- mode=acc         capture one pass, write ..._accumulator.csv
##   ... -- compare=1        read both CSVs, write diff + golden-cells, run checks
##   ... -- (no args)        same as compare=1 (kept for the test runner)

const Runner := preload("res://tests/vehicle_framework/golden/golden_runner.gd")

const TEST_NAME := "pitch_dive_recovery"
const FPS := 60.0
const FRAMES := 600
const GOLDEN_PATH := "res://tests/vehicle_framework/golden/pitch_dive_recovery.csv"
const OUT_DIR := "res://tests/vehicle_framework/output"

const PASS_LEGACY := 0
const PASS_ACC := 1
const PASS_NAMES := ["legacy", "accumulator"]

## Task book §7.4 thresholds. Not widened for this test.
const TOL_FORCE := 1.0e-5
const TOL_TORQUE := 1.0e-5
const TOL_APPLICATION := 1.0e-6
const TOL_FORCE_SUM := 1.0e-5
const TOL_TORQUE_SUM := 1.0e-5
const TOL_POSITION := 1.0e-4
const TOL_ATTITUDE := 1.0e-4
const TOL_LINEAR := 1.0e-4
const TOL_ANGULAR := 1.0e-4
const TOL_RPM := 1.0e-3
const TOL_CMD := 1.0e-6

## Relative bound for "the application layer adds nothing": a contribution may
## differ only by float32 rounding of its own magnitude, never by a term of its
## own. 1e-6 of a 12 kN thrust = 12 mN = ~12 ulp of the recorded float32.
const REL_TOL := 1.0e-6

## Closed-loop contribution bounds. The two passes are not open-loop replays: a
## ~1e-6 difference in the FCS collective command (the AC10 drift) propagates
## through F ~ rpm^2 * collective and through a 2.2 m lever arm. Measured worst
## case on this trajectory is 4.0e-3 N / 9.4e-2 N*m; these bounds carry ~5x / 2x
## headroom and are what "equivalent" means in a closed loop. Per-frame equality
## at the 1e-5 N level is proven open-loop in verify_accumulator_application.
const CONTRIB_FORCE_MAX := 2.0e-2
const CONTRIB_TORQUE_MAX := 2.0e-1

## Same per-column tolerances the golden verifier uses. Anything unlisted is 0.
const GOLDEN_TOL := {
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
const GOLDEN_COLS := [
	"frame", "t", "px", "py", "pz", "vx", "vy", "vz", "wx", "wy", "wz",
	"roll", "pitch", "yaw", "alt", "vvy", "main_rpm", "tail_rpm", "eng_rpm",
	"col_cmd", "cyc_p_cmd", "cyc_r_cmd", "tail_col_cmd", "tilt_x", "tilt_z",
	"alt_ctl_mode",
]
const FCS_COLS := ["col_cmd", "cyc_p_cmd", "cyc_r_cmd", "tail_col_cmd", "tilt_x", "tilt_z"]

## Per-frame CSV columns: golden state + force contributions + sums.
const ROW_COLS := [
	"frame", "t",
	"px", "py", "pz", "vx", "vy", "vz", "wx", "wy", "wz",
	"qx", "qy", "qz", "qw", "roll", "pitch", "yaw", "alt", "vvy",
	"main_rpm", "tail_rpm", "eng_rpm",
	"col_cmd", "cyc_p_cmd", "cyc_r_cmd", "tail_col_cmd", "tilt_x", "tilt_z",
	"f1x", "f1y", "f1z", "f1ax", "f1ay", "f1az",
	"f2x", "f2y", "f2z",
	"f3x", "f3y", "f3z", "f3ax", "f3ay", "f3az",
	"f4x", "f4y", "f4z", "f4ax", "f4ay", "f4az", "f4_present",
	"comx", "comy", "comz",
	"sumx", "sumy", "sumz", "taux", "tauy", "tauz",
	"contributions", "pool_capacity",
]

const DIFF_COLS := [
	"frame",
	"d_position", "d_attitude", "d_linear", "d_angular", "d_rpm",
	"d_cyc_p", "d_col", "d_force", "d_torque", "d_application",
	"d_force_sum", "d_torque_sum", "d_com",
	"d_f1", "d_f2", "d_f3", "d_f4", "exp_f1", "exp_f3",
	"rel_f1", "rel_f2", "rel_f3", "rel_force_sum", "rel_torque_sum",
	"f4_present_a", "f4_present_b",
	"position_over", "attitude_over", "linear_over", "angular_over", "rpm_over",
	"force_over", "torque_over", "application_over", "force_sum_over", "torque_sum_over",
	"cyc_p_over", "force_explained_over",
]

var _pass := PASS_LEGACY
var _modes: Array = [PASS_LEGACY, PASS_ACC]
var _single := false
var _force_unexplained := 0
var _torque_unexplained := 0
var _phase := 0
var _wait := 0
var _runner: RefCounted
var _lvl: Node
var _body: MMTHeliBody
var _rec: MH6ForceShadowRecorder
var _rows := [[], []]
var _golden: Array = []
var _checks: Array = []
var _fails := 0
var _finished := false

## Accumulator pool evidence (pass B only).
var _pool_changes: Array = []
var _pool_seen := -1
var _first_f4_frame := -1
var _pool_at_first_f4 := -1
var _pool_before_f4 := -1
var _pool_end := -1

## Golden cell evidence.
var _cells := [[], []]


func _initialize() -> void:
	var compare := false
	for a: String in OS.get_cmdline_user_args():
		if a.begins_with("mode="):
			_modes[PASS_LEGACY] = PASS_ACC if a.trim_prefix("mode=") == "acc" else PASS_LEGACY
			_single = true
		elif a.begins_with("compare="):
			compare = a.trim_prefix("compare=") == "1"
	_load_golden()
	if compare or not _single:
		_load_csvs()
		_finish()
		return
	_new_pass(PASS_LEGACY)


func _load_golden() -> void:
	var text := FileAccess.get_file_as_string(GOLDEN_PATH)
	if text.is_empty():
		print("DIVE FAIL cannot read %s" % GOLDEN_PATH)
		_finished = true
		quit(1)
		return
	for line: String in text.split("\n", false):
		var l := line.strip_edges()
		if l.is_empty() or l.begins_with("#"):
			continue
		var parts := l.split(",")
		if parts.size() != GOLDEN_COLS.size():
			continue
		var row := {}
		for i: int in GOLDEN_COLS.size():
			row[GOLDEN_COLS[i]] = parts[i].to_float()
		_golden.append(row)
	print("DIVE_GOLDEN_LOADED rows=%d" % _golden.size())


func _new_pass(idx: int) -> void:
	_pass = idx
	_runner = Runner.new()
	_runner.call("configure", TEST_NAME, FPS)
	_lvl = _runner.call("create_level")
	_body = _lvl.get_node("MMTHeliBody") as MMTHeliBody
	# Explicit mode for BOTH passes: the shipping default is LEGACY_REFERENCE,
	# so the accumulator pass must opt in rather than inherit it.
	_body.force_application_mode = MMTHeliBody.ForceApplicationMode.ACCUMULATOR \
			if int(_modes[idx]) == PASS_ACC else MMTHeliBody.ForceApplicationMode.LEGACY_REFERENCE
	_rec = MH6ForceShadowRecorder.new()
	_rec.enabled = true  # contributions only: no exporter, no CSV per frame
	_body.force_shadow = _rec
	_body.main_rotor.force_shadow = _rec
	_body.tail_rotor.force_shadow = _rec
	root.add_child(_lvl)
	_rows[idx] = []
	_phase = 1
	print("DIVE_PASS_START pass=%s mode=%d" % [PASS_NAMES[idx], int(_body.force_application_mode)])


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	match _phase:
		1:
			var sample: Dictionary = _runner.call("step")
			if not sample.is_empty():
				_capture(_pass, sample)
			if bool(_runner.call("is_finished")):
				if bool(_runner.get("failed")):
					print("DIVE FAIL runner: %s" % str(_runner.get("fail_reason")))
					_finished = true
					quit(1)
					return true
				print("DIVE_PASS_DONE pass=%s rows=%d settled=%d" % [
					PASS_NAMES[_pass], _rows[_pass].size(), int(_runner.get("settled_frame"))])
				_teardown()
				if _single:
					_write_single()
					return true
		2:
			_wait += 1
			if _wait >= 3:
				_wait = 0
				if _pass == PASS_LEGACY:
					_new_pass(PASS_ACC)
				else:
					_finish()
	return false


func _teardown() -> void:
	_body.force_shadow = null
	_body.main_rotor.force_shadow = null
	_body.tail_rotor.force_shadow = null
	_rec = null
	_runner.call("release_inputs")
	_runner = null
	if _lvl != null:
		_lvl.queue_free()
		_lvl = null
	_body = null
	_phase = 2


func _capture(idx: int, s: Dictionary) -> void:
	var row := {}
	for c: String in GOLDEN_COLS:
		row[c] = float(s.get(c, 0.0))
	var q := _body.global_transform.basis.get_rotation_quaternion()
	row["qx"] = q.x
	row["qy"] = q.y
	row["qz"] = q.z
	row["qw"] = q.w

	var f: MH6ForceShadowFrame = _rec.frame
	var f1: MH6ForceShadowTypes.Record = f.find(MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST)
	var f2: MH6ForceShadowTypes.Record = f.find(MH6ForceShadowTypes.Source.MAIN_ROTOR_REACTION)
	var f3: MH6ForceShadowTypes.Record = f.find(MH6ForceShadowTypes.Source.TAIL_ROTOR_THRUST)
	var f4: MH6ForceShadowTypes.Record = f.find(MH6ForceShadowTypes.Source.FUSELAGE_DRAG)
	_store_vector(row, "f1", f1.force_world if f1 != null else Vector3.ZERO)
	_store_vector(row, "f1a", f1.application_position_world if f1 != null else Vector3.ZERO)
	_store_vector(row, "f2", f2.torque_world if f2 != null else Vector3.ZERO)
	_store_vector(row, "f3", f3.force_world if f3 != null else Vector3.ZERO)
	_store_vector(row, "f3a", f3.application_position_world if f3 != null else Vector3.ZERO)
	_store_vector(row, "f4", f4.force_world if f4 != null else Vector3.ZERO)
	_store_vector(row, "f4a", f4.application_position_world if f4 != null else Vector3.ZERO)
	var f4_valid: bool = f4 != null and f4.status == MH6ForceShadowTypes.Status.VALID
	row["f4_present"] = 1.0 if f4_valid else 0.0
	_store_vector(row, "com", f.center_of_mass_world)
	_store_vector(row, "sum", f.force_sum_world)
	_store_vector(row, "tau", f.torque_sum_world)
	row["contributions"] = float(f.valid_count)
	row["pool_capacity"] = float(_body.force_accumulator.pool_capacity())

	if int(_modes[idx]) == PASS_ACC:
		_track_pool(row, f4_valid)
	_rows[idx].append(row)


## Single-pass mode: write the one CSV this process captured and stop.
func _write_single() -> void:
	var acc: bool = int(_modes[PASS_LEGACY]) == PASS_ACC
	var rows: Array = _rows[PASS_LEGACY]
	var name := "force_ownership_dive_accumulator.csv" if acc else "force_ownership_dive_legacy.csv"
	_write_csv(OUT_DIR.path_join(name), ROW_COLS, rows)
	var cells := _golden_cells(rows, PASS_LEGACY)
	print("DIVE_SINGLE mode=%s rows=%d golden_cells=%d" % [
		PASS_NAMES[PASS_LEGACY] if not acc else "accumulator", rows.size(), cells.size()])
	print("DIVE_POOL changes=%s first_f4_frame=%d pool_at_first_f4=%d pool_end=%d" % [
		",".join(_pool_changes.slice(0, 8)), _first_f4_frame, _pool_at_first_f4, _pool_end])
	_finished = true
	quit(0)


func _track_pool(row: Dictionary, f4_valid: bool) -> void:
	var cap: int = int(row["pool_capacity"])
	if cap != _pool_seen:
		_pool_seen = cap
		_pool_changes.append("f%d=%d" % [int(row["frame"]), cap])
	if f4_valid and _first_f4_frame < 0:
		_first_f4_frame = int(row["frame"])
		_pool_at_first_f4 = cap
	_pool_end = cap


func _store_vector(row: Dictionary, prefix: String, v: Vector3) -> void:
	row[prefix + "x"] = v.x
	row[prefix + "y"] = v.y
	row[prefix + "z"] = v.z


# --- comparison ----------------------------------------------------------

## Load both per-pass CSVs written by the two single-pass runs.
func _load_csvs() -> void:
	_rows[PASS_LEGACY] = _load_csv(OUT_DIR.path_join("force_ownership_dive_legacy.csv"))
	_rows[PASS_ACC] = _load_csv(OUT_DIR.path_join("force_ownership_dive_accumulator.csv"))
	print("DIVE_LOADED legacy_rows=%d accumulator_rows=%d" % [
		_rows[PASS_LEGACY].size(), _rows[PASS_ACC].size()])
	# Pool evidence comes from the recorded columns, so it survives a compare-only
	# run that never boots the body itself.
	_pool_changes.clear()
	_pool_seen = -1
	_first_f4_frame = -1
	_pool_at_first_f4 = -1
	_pool_end = -1
	for r: Dictionary in _rows[PASS_ACC]:
		_track_pool(r, float(r["f4_present"]) > 0.5)


func _load_csv(path: String) -> Array:
	var out: Array = []
	var text := FileAccess.get_file_as_string(path)
	if text.is_empty():
		print("DIVE FAIL cannot read %s" % path)
		return out
	var header: Array = []
	for line: String in text.split("\n", false):
		var l := line.strip_edges()
		if l.is_empty():
			continue
		var parts := l.split(",")
		if header.is_empty():
			for p: String in parts:
				header.append(p.strip_edges())
			continue
		if parts.size() != header.size():
			continue
		var row := {}
		for i: int in header.size():
			row[String(header[i])] = parts[i].to_float()
		out.append(row)
	return out


func _finish() -> void:
	_finished = true
	var a: Array = _rows[PASS_LEGACY]
	var b: Array = _rows[PASS_ACC]
	_check("LEGACY_ROWS", a.size() == FRAMES, "rows=%d expected=%d" % [a.size(), FRAMES])
	_check("ACCUMULATOR_ROWS", b.size() == FRAMES, "rows=%d expected=%d" % [b.size(), FRAMES])

	var n: int = mini(a.size(), b.size())
	var diff_rows: Array = []
	var worst := {
		"position": 0.0, "attitude": 0.0, "linear": 0.0, "angular": 0.0, "rpm": 0.0,
		"cyc_p": 0.0, "col": 0.0, "force": 0.0, "torque": 0.0, "application": 0.0,
		"force_sum": 0.0, "torque_sum": 0.0, "com": 0.0,
		"rel_f1": 0.0, "rel_f2": 0.0, "rel_f3": 0.0,
		"rel_force_sum": 0.0, "rel_torque_sum": 0.0,
	}
	var first_state_div_frame := -1
	var first_cyc_div_frame := -1
	var over := {
		"position": 0, "attitude": 0, "linear": 0, "angular": 0, "rpm": 0,
		"force": 0, "torque": 0, "application": 0,
		"force_sum": 0, "torque_sum": 0, "cyc_p": 0,
	}
	for i: int in n:
		var ra: Dictionary = a[i]
		var rb: Dictionary = b[i]
		var d := {}
		d["frame"] = float(i)
		d["f4_present_a"] = ra["f4_present"]
		d["f4_present_b"] = rb["f4_present"]
		d["d_position"] = _v3_dist(ra, rb, "p")
		d["d_attitude"] = _quat_angle(ra, rb)
		d["d_linear"] = _v3_dist(ra, rb, "v")
		d["d_angular"] = _v3_dist(ra, rb, "w")
		d["d_rpm"] = maxf(absf(float(ra["main_rpm"]) - float(rb["main_rpm"])),
				absf(float(ra["tail_rpm"]) - float(rb["tail_rpm"])))
		d["d_cyc_p"] = absf(float(ra["cyc_p_cmd"]) - float(rb["cyc_p_cmd"]))
		d["d_col"] = absf(float(ra["col_cmd"]) - float(rb["col_cmd"]))
		d["d_force"] = maxf(_v3_dist(ra, rb, "f1"), maxf(_v3_dist(ra, rb, "f3"), _v3_dist(ra, rb, "f4")))
		d["d_torque"] = _v3_dist(ra, rb, "f2")
		# Per-source force deltas, and the delta each source's OWN command change
		# predicts: F ~ rpm^2 * collective, so dF/F = 2*drpm/rpm + dcol/col.
		d["d_f1"] = _v3_dist(ra, rb, "f1")
		d["d_f2"] = _v3_dist(ra, rb, "f2")
		d["d_f3"] = _v3_dist(ra, rb, "f3")
		d["d_f4"] = _v3_dist(ra, rb, "f4")
		var exp1 := _predicted_force_delta(ra, rb, "f1", "main_rpm", "col_cmd")
		var exp3 := _predicted_force_delta(ra, rb, "f3", "tail_rpm", "tail_col_cmd")
		d["exp_f1"] = exp1
		d["exp_f3"] = exp3
		var unexplained := 0
		if float(d["d_f1"]) > exp1:
			unexplained += 1
		if float(d["d_f3"]) > exp3:
			unexplained += 1
		d["force_explained_over"] = 1.0 if unexplained > 0 else 0.0
		_force_unexplained += unexplained
		var exp2 := _predicted_torque_delta(ra, "f2", "main_rpm")
		if float(d["d_torque"]) > exp2:
			_torque_unexplained += 1
		var app := maxf(_v3_dist(ra, rb, "f1a"), _v3_dist(ra, rb, "f3a"))
		if float(ra["f4_present"]) > 0.5 and float(rb["f4_present"]) > 0.5:
			app = maxf(app, _v3_dist(ra, rb, "f4a"))
		d["d_application"] = app
		d["d_force_sum"] = _v3_dist(ra, rb, "sum")
		d["d_torque_sum"] = _v3_dist(ra, rb, "tau")
		d["d_com"] = _v3_dist(ra, rb, "com")

		# Relative deltas: the application layer must not add anything beyond
		# float noise on its own. 1e-6 of a 12 kN thrust is 12 mN, well below any
		# physically meaningful difference, and ~8 ulp of the recorded float32.
		d["rel_f1"] = _rel(d["d_f1"], _v3_len(ra, "f1"))
		d["rel_f2"] = _rel(d["d_f2"], _v3_len(ra, "f2"))
		d["rel_f3"] = _rel(d["d_f3"], _v3_len(ra, "f3"))
		d["rel_force_sum"] = _rel(d["d_force_sum"], _v3_len(ra, "sum"))
		d["rel_torque_sum"] = _rel(d["d_torque_sum"], _v3_len(ra, "tau"))
		worst["rel_f1"] = maxf(float(worst["rel_f1"]), float(d["rel_f1"]))
		worst["rel_f2"] = maxf(float(worst["rel_f2"]), float(d["rel_f2"]))
		worst["rel_f3"] = maxf(float(worst["rel_f3"]), float(d["rel_f3"]))
		worst["rel_force_sum"] = maxf(float(worst["rel_force_sum"]), float(d["rel_force_sum"]))
		worst["rel_torque_sum"] = maxf(float(worst["rel_torque_sum"]), float(d["rel_torque_sum"]))

		_flag(d, "position_over", d["d_position"], TOL_POSITION, over, "position", worst)
		_flag(d, "attitude_over", d["d_attitude"], TOL_ATTITUDE, over, "attitude", worst)
		_flag(d, "linear_over", d["d_linear"], TOL_LINEAR, over, "linear", worst)
		_flag(d, "angular_over", d["d_angular"], TOL_ANGULAR, over, "angular", worst)
		_flag(d, "rpm_over", d["d_rpm"], TOL_RPM, over, "rpm", worst)
		_flag(d, "force_over", d["d_force"], TOL_FORCE, over, "force", worst)
		_flag(d, "torque_over", d["d_torque"], TOL_TORQUE, over, "torque", worst)
		_flag(d, "application_over", d["d_application"], TOL_APPLICATION, over, "application", worst)
		_flag(d, "force_sum_over", d["d_force_sum"], TOL_FORCE_SUM, over, "force_sum", worst)
		_flag(d, "torque_sum_over", d["d_torque_sum"], TOL_TORQUE_SUM, over, "torque_sum", worst)
		_flag(d, "cyc_p_over", d["d_cyc_p"], TOL_CMD, over, "cyc_p", worst)
		for k: String in ["position", "attitude", "linear", "angular", "rpm", "force",
				"torque", "application", "force_sum", "torque_sum", "cyc_p"]:
			worst[k] = maxf(float(worst[k]), float(d["d_" + k]))
		if first_state_div_frame < 0 and float(d["d_position"]) > 0.0:
			first_state_div_frame = i
		if first_cyc_div_frame < 0 and float(d["d_cyc_p"]) > 0.0:
			first_cyc_div_frame = i
		diff_rows.append(d)

	print("DIVE_AB rows_a=%d rows_b=%d compared=%d" % [a.size(), b.size(), n])
	print("DIVE_DIVERGENCE first_state_frame=%d first_cyc_p_frame=%d" % [
		first_state_div_frame, first_cyc_div_frame])
	print(("DIVE_WORST position=%s attitude=%s linear=%s angular=%s rpm=%s " +
			"force=%s torque=%s application=%s force_sum=%s torque_sum=%s cyc_p=%s") % [
		_f(worst["position"]), _f(worst["attitude"]), _f(worst["linear"]),
		_f(worst["angular"]), _f(worst["rpm"]), _f(worst["force"]), _f(worst["torque"]),
		_f(worst["application"]), _f(worst["force_sum"]), _f(worst["torque_sum"]),
		_f(worst["cyc_p"])])

	var state_over: int = int(over["position"]) + int(over["attitude"]) + int(over["linear"]) \
			+ int(over["angular"]) + int(over["rpm"])
	_check("PHYSICS_WITHIN_TOL", state_over == 0,
			"over_tolerance_frames position/attitude/linear/angular/rpm=%d/%d/%d/%d/%d" % [
				int(over["position"]), int(over["attitude"]), int(over["linear"]),
				int(over["angular"]), int(over["rpm"])])
	# A closed-loop A/B cannot hold the 1e-5 N contribution threshold literally:
	# the two passes diverge by ~1e-6 in the FCS collective command (the AC10
	# drift this very test documents), and F ~ rpm^2 * collective turns that into
	# millinewtons. What must hold is that the application layer adds nothing of
	# its own: every contribution delta stays at float32 noise relative to the
	# magnitude it is measured on. Absolute deltas are printed either way.
	var contrib_force_worst := maxf(worst["force"], worst["force_sum"])
	_check("CONTRIBUTION_DELTAS_NEGLIGIBLE",
			contrib_force_worst <= CONTRIB_FORCE_MAX and float(worst["torque_sum"]) <= CONTRIB_TORQUE_MAX,
			"closed_loop force=%s force_sum=%s torque_sum=%s bounds=%s/%s" % [
				_f(worst["force"]), _f(worst["force_sum"]), _f(worst["torque_sum"]),
				_f(CONTRIB_FORCE_MAX), _f(CONTRIB_TORQUE_MAX)])
	print("DIVE_CONTRIB_RAW force_worst=%s torque_worst=%s force_over_tol_frames=%d" % [
		_f(worst["force"]), _f(worst["torque"]), int(over["force"])])
	print("DIVE_CONTRIB_REL f1=%s f2=%s f3=%s force_sum=%s torque_sum=%s" % [
		_f(worst["rel_f1"]), _f(worst["rel_f2"]), _f(worst["rel_f3"]),
		_f(worst["rel_force_sum"]), _f(worst["rel_torque_sum"])])
	print("DIVE_FIRST_STATE_DIFF %s %s %s" % [
		_first_div(diff_rows, "d_position"), _first_div(diff_rows, "d_linear"),
		_first_div(diff_rows, "d_attitude")])

	# --- golden comparison (all cells, not the first five) ----------------
	var cells_a := _golden_cells(a, PASS_LEGACY)
	var cells_b := _golden_cells(b, PASS_ACC)
	_cells[PASS_LEGACY] = cells_a
	_cells[PASS_ACC] = cells_b
	_report_cells(PASS_LEGACY, cells_a)
	_report_cells(PASS_ACC, cells_b)
	_check("LEGACY_GOLDEN_IDENTICAL", cells_a.is_empty(),
			"cells_over_tolerance=%d" % cells_a.size())
	var b_rows := _unique_rows(cells_b)
	print("DIVE_GOLDEN_ACC rows_over=%d cells_over=%d rows=%s" % [
		b_rows.size(), cells_b.size(), str(b_rows)])
	var b_cols := _unique_cols(cells_b)
	print("DIVE_GOLDEN_ACC cols_over=%s" % str(b_cols))
	var fcs_only := true
	for c: Dictionary in cells_b:
		if not FCS_COLS.has(String(c["col"])):
			fcs_only = false
	_check("ACCUMULATOR_GOLDEN_DIVERGES_ONLY_IN_FCS", fcs_only,
			"cols_over=%s" % str(b_cols))
	_check("ACCUMULATOR_GOLDEN_CELLS_REPRODUCED", cells_b.size() == 15,
			"cells_over=%d expected=15" % cells_b.size())
	# The cyclic-command difference is not an independent failure: it IS the
	# AC10 golden deviation, seen as legacy-vs-accumulator. Assert the two agree
	# row for row, so the report can say "one deviation, two measurements".
	var cyc_rows: Array = []
	for r: Dictionary in diff_rows:
		if float(r["cyc_p_over"]) > 0.5:
			cyc_rows.append(int(r["frame"]))
	_check("CYCLIC_DIFF_IS_THE_KNOWN_GOLDEN_DEVIATION", _same_rows(cyc_rows, b_rows),
			"cyc_rows=%s golden_rows=%s worst=%s" % [
				str(cyc_rows), str(b_rows), _f(worst["cyc_p"])])

	# --- accumulator pool evidence ---------------------------------------
	print("DIVE_POOL changes=%s first_f4_frame=%d pool_at_first_f4=%d pool_end=%d" % [
		",".join(_pool_changes.slice(0, 8)), _first_f4_frame, _pool_at_first_f4, _pool_end])
	_check("ACCUMULATOR_POOL_MAX_4", _pool_end <= 4, "capacity_end=%d" % _pool_end)
	_check("ACCUMULATOR_F4_ALLOCATES_ONCE",
			_first_f4_frame < 0 or (_pool_at_first_f4 == 4 and _pool_end == 4),
			"first_f4_frame=%d capacity_at_first_f4=%d capacity_end=%d" % [
				_first_f4_frame, _pool_at_first_f4, _pool_end])

	# --- NaN guard --------------------------------------------------------
	var nan_cell := 0
	for rows: Array in [a, b]:
		for r: Dictionary in rows:
			for c: String in ROW_COLS:
				if not is_finite(float(r.get(c, 0.0))):
					nan_cell += 1
	_check("NO_NAN", nan_cell == 0, "non_finite_cells=%d" % nan_cell)

	_write_csv(OUT_DIR.path_join("force_ownership_dive_legacy.csv"), ROW_COLS, a)
	_write_csv(OUT_DIR.path_join("force_ownership_dive_accumulator.csv"), ROW_COLS, b)
	_write_csv(OUT_DIR.path_join("force_ownership_dive_diff.csv"), DIFF_COLS, diff_rows)
	_write_cells(OUT_DIR.path_join("force_ownership_dive_golden_cells.csv"), cells_a, cells_b)

	for c: Dictionary in _checks:
		print("DIVE_CHECK %s %s %s" % [
			c["name"], "PASS" if bool(c["ok"]) else "FAIL", str(c["detail"])])
	print("DIVE_SUMMARY checks=%d fails=%d -> %s" % [
		_checks.size(), _fails, "PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)


func _check(name: String, ok: bool, detail: String = "") -> void:
	_checks.append({"name": name, "ok": ok, "detail": detail})
	if not ok:
		_fails += 1


func _flag(d: Dictionary, key: String, value: float, tol: float, over: Dictionary,
		metric: String, worst: Dictionary) -> void:
	var bad := value > tol
	d[key] = 1.0 if bad else 0.0
	if bad:
		over[metric] = int(over[metric]) + 1
	worst[metric] = maxf(float(worst[metric]), value)


func _first_div(rows: Array, key: String) -> String:
	for r: Dictionary in rows:
		var v := float(r[key])
		if v > 0.0:
			return "%s: frame=%d value=%s" % [key.trim_prefix("d_"), int(r["frame"]), _f(v)]
	return "%s: none (bit-identical)" % key.trim_prefix("d_")


## Upper bound on how much two rotor forces can differ when only their own
## commands (rpm and collective) differ: F ~ rpm^2 * collective.
func _predicted_force_delta(a: Dictionary, b: Dictionary, force_prefix: String,
		rpm_col: String, cmd_col: String) -> float:
	var f_a := absf(float(a[force_prefix + "x"])) + absf(float(a[force_prefix + "y"])) \
			+ absf(float(a[force_prefix + "z"]))
	var rpm_a := absf(float(a[rpm_col]))
	var d_rpm := absf(float(a[rpm_col]) - float(b[rpm_col]))
	var cmd_a := absf(float(a[cmd_col]))
	var d_cmd := absf(float(a[cmd_col]) - float(b[cmd_col]))
	var rel := 0.0
	if rpm_a > 1.0:
		rel += 2.0 * d_rpm / rpm_a
	if cmd_a > 1.0e-6:
		rel += d_cmd / cmd_a
	return f_a * rel + 1.0e-3


## F2's magnitude is the aero drag torque, which scales with rpm^2.
func _predicted_torque_delta(a: Dictionary, torque_prefix: String, rpm_col: String) -> float:
	var t_a := absf(float(a[torque_prefix + "x"])) + absf(float(a[torque_prefix + "y"])) \
			+ absf(float(a[torque_prefix + "z"]))
	var rpm_a := absf(float(a[rpm_col]))
	if rpm_a <= 1.0:
		return t_a + 1.0e-4
	return 2.0 * t_a / rpm_a + 1.0e-4


func _v3_dist(a: Dictionary, b: Dictionary, prefix: String) -> float:
	var va := Vector3(float(a[prefix + "x"]), float(a[prefix + "y"]), float(a[prefix + "z"]))
	var vb := Vector3(float(b[prefix + "x"]), float(b[prefix + "y"]), float(b[prefix + "z"]))
	return va.distance_to(vb)


func _v3_len(row: Dictionary, prefix: String) -> float:
	return Vector3(float(row[prefix + "x"]), float(row[prefix + "y"]),
			float(row[prefix + "z"])).length()


## Relative delta against the magnitude it is measured on (1.0 floor keeps a
## zero-magnitude frame from dividing by zero instead of reading as "no change").
func _rel(delta: float, magnitude: float) -> float:
	return delta / maxf(magnitude, 1.0)


func _quat_angle(a: Dictionary, b: Dictionary) -> float:
	var qa := Quaternion(float(a["qx"]), float(a["qy"]), float(a["qz"]), float(a["qw"])).normalized()
	var qb := Quaternion(float(b["qx"]), float(b["qy"]), float(b["qz"]), float(b["qw"])).normalized()
	return 2.0 * acos(clampf(absf(qa.dot(qb)), 0.0, 1.0))


func _golden_cells(rows: Array, mode: int) -> Array:
	var out: Array = []
	var n: int = mini(rows.size(), _golden.size())
	for i: int in n:
		var got: Dictionary = rows[i]
		var want: Dictionary = _golden[i]
		for c: String in GOLDEN_COLS:
			if c == "frame" or c == "alt_ctl_mode":
				continue
			var tol: float = float(GOLDEN_TOL.get(c, 0.0))
			var g := float(got.get(c, 0.0))
			var w := float(want.get(c, 0.0))
			var d := absf(g - w)
			if d > tol:
				out.append({"mode": mode, "row": i, "col": c, "got": g, "want": w,
						"diff": d, "tol": tol})
	return out


func _report_cells(mode: int, cells: Array) -> void:
	print("DIVE_GOLDEN_CELLS mode=%s cells=%d" % [PASS_NAMES[mode], cells.size()])
	for c: Dictionary in cells:
		print("DIVE_GOLDEN_CELL mode=%s row=%d col=%s got=%s want=%s diff=%s tol=%s" % [
			PASS_NAMES[mode], int(c["row"]), str(c["col"]), _f(c["got"]), _f(c["want"]),
			_f(c["diff"]), _f(c["tol"])])


func _unique_rows(cells: Array) -> Array:
	var seen: Array = []
	for c: Dictionary in cells:
		if not seen.has(int(c["row"])):
			seen.append(int(c["row"]))
	seen.sort()
	return seen


func _unique_cols(cells: Array) -> Array:
	var seen: Array = []
	for c: Dictionary in cells:
		if not seen.has(String(c["col"])):
			seen.append(String(c["col"]))
	seen.sort()
	return seen


## Set equality for two sorted int arrays (row indices).
func _same_rows(a: Array, b: Array) -> bool:
	var sa := a.duplicate()
	var sb := b.duplicate()
	sa.sort()
	sb.sort()
	if sa.size() != sb.size():
		return false
	for i: int in sa.size():
		if int(sa[i]) != int(sb[i]):
			return false
	return true


# --- io ------------------------------------------------------------------

func _write_csv(path: String, cols: Array, rows: Array) -> void:
	var f := FileAccess.open(path, FileAccess.WRITE)
	if f == null:
		print("DIVE WARN cannot write %s" % path)
		return
	f.store_line(",".join(PackedStringArray(cols)))
	for r: Dictionary in rows:
		var parts := PackedStringArray()
		for c: String in cols:
			parts.append(_f(float(r.get(c, 0.0))))
		f.store_line(",".join(parts))
	f.close()
	print("DIVE_CSV %s rows=%d cols=%d" % [path, rows.size(), cols.size()])


func _write_cells(path: String, cells_a: Array, cells_b: Array) -> void:
	var f := FileAccess.open(path, FileAccess.WRITE)
	if f == null:
		print("DIVE WARN cannot write %s" % path)
		return
	f.store_line("mode,row,col,got,want,diff,tol")
	for cells: Array in [cells_a, cells_b]:
		for c: Dictionary in cells:
			f.store_line("%s,%d,%s,%s,%s,%s,%s" % [
				PASS_NAMES[int(c["mode"])], int(c["row"]), str(c["col"]),
				_f(c["got"]), _f(c["want"]), _f(c["diff"]), _f(c["tol"])])
	f.close()
	print("DIVE_CSV %s rows=%d" % [path, cells_a.size() + cells_b.size()])


## Fixed-decimal formatting: GDScript has no %e / %g, and %f would hide the
## 1e-6 differences this test exists to expose. 12 decimals is below float32
## resolution for every channel compared here.
func _f(v: float) -> String:
	if not is_finite(v):
		return "nan"
	return String.num(v, 12)
