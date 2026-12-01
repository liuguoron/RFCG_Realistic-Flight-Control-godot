extends SceneTree

## Phase 2B-02.2 - CSV integrity of the delivered files.
##
## The Phase 2B-02.1 exporter joined fields with a bare comma, so the summary's
## `stage_order = "F2,F1,F3,F4"` added three columns to every data row and shifted
## every column after it. This test is the regression guard: it parses the REAL
## delivered files with a strict RFC 4180 reader (the same rules a standard tool
## applies) and asserts field counts, the round-trip of `stage_order`, and that
## the D3 speed columns can still be re-verified from the file alone.
##
## Run AFTER capture_force_shadow.gd:
##   --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_csv_format.gd

const OUT_DIR := "res://tests/vehicle_framework/output"
const CASES := {
	"mh6_force_shadow_hover": 240,
	"mh6_force_shadow_attitude": 240,
	"mh6_force_shadow_forward": 300,
}
const RPM_PER_RAD_S := 9.5493

var _checks: int = 0
var _fails: int = 0


func _initialize() -> void:
	print("CSV_FORMAT godot=%s" % Engine.get_version_info()["string"])
	_run()
	print("CSV SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("CSV RESULT %s" % ("PASS" if _fails == 0 else "FAIL"))
	quit(0 if _fails == 0 else 1)


func _run() -> void:
	for base: String in CASES.keys():
		var expected_rows: int = CASES[base]
		_check_summary(base, expected_rows)
		_check_rows(base)
	# Escaping itself: a synthetic frame must still round-trip through a parser.
	_check_escaping()


## Header field count must equal every data row's field count, and the summary
## must carry exactly one row per physics frame.
func _check_summary(base: String, expected_rows: int) -> void:
	var path: String = "%s/%s_summary.csv" % [OUT_DIR, base]
	var parsed: Dictionary = _parse_file(path)
	if not parsed.get("ok", false):
		_check("SUMMARY_READABLE %s" % base, false, String(parsed.get("error", "?")))
		return
	var header: PackedStringArray = parsed["header"]
	var rows: Array = parsed["rows"]
	_check("SUMMARY_ROWS_%s" % base, rows.size() == expected_rows,
			"parsed %d data rows, expected %d" % [rows.size(), expected_rows])
	var width: int = header.size()
	var bad: int = 0
	var first_bad: String = ""
	for i: int in rows.size():
		var row: PackedStringArray = rows[i]
		if row.size() != width:
			bad += 1
			if first_bad.is_empty():
				first_bad = "row %d has %d fields (header %d)" % [i + 1, row.size(), width]
	_check("SUMMARY_WIDTH_%s" % base, bad == 0 and width == 40,
			"header=%d cols, %d/%d rows match %s" % [
				width, rows.size() - bad, rows.size(), first_bad])
	# stage_order must survive as ONE field with its commas intact.
	var stage_col: int = header.find("stage_order")
	var stage_ok: int = 0
	var stage_values: Dictionary = {}
	for row: PackedStringArray in rows:
		var value: String = row[stage_col] if stage_col >= 0 and stage_col < row.size() else "<missing>"
		stage_values[value] = int(stage_values.get(value, 0)) + 1
		if value == "F2,F1,F3,F4":
			stage_ok += 1
	_check("SUMMARY_STAGE_ORDER_%s" % base, stage_ok == rows.size(),
			"parsed values=%s (%d/%d == F2,F1,F3,F4)" % [
				", ".join(stage_values.keys()), stage_ok, rows.size()])
	# D3 must be re-verifiable from the persisted numbers alone.
	var c_before: int = header.find("spin_vel_before_integrate")
	var c_after: int = header.find("spin_vel_after_integrate")
	var c_proj: int = header.find("spin_vel_after_projection")
	var c_f1: int = header.find("rpm_used_for_f1")
	var c_f2: int = header.find("rpm_used_for_f2")
	_check("SUMMARY_D3_COLUMNS_%s" % base,
			c_before >= 0 and c_after >= 0 and c_proj >= 0 and c_f1 >= 0 and c_f2 >= 0,
			"indices before=%d after=%d proj=%d f1=%d f2=%d" % [
				c_before, c_after, c_proj, c_f1, c_f2])
	if c_after < 0 or c_f1 < 0:
		return
	var chain_pairs: int = 0
	var chain_ok: int = 0
	var chain_worst: float = 0.0
	var rpm_ok: int = 0
	var rpm_worst: float = 0.0
	for i: int in rows.size():
		var row: PackedStringArray = rows[i]
		var after: float = row[c_after].to_float()
		var f1: float = row[c_f1].to_float()
		var err: float = absf(f1 - absf(after) * RPM_PER_RAD_S)
		rpm_worst = maxf(rpm_worst, err)
		if err <= 0.01:
			rpm_ok += 1
		if i == 0:
			continue
		var prev: PackedStringArray = rows[i - 1]
		var before: float = row[c_before].to_float()
		var proj_prev: float = prev[c_proj].to_float()
		chain_pairs += 1
		chain_worst = maxf(chain_worst, absf(before - proj_prev))
		if absf(before - proj_prev) <= 1.0e-5:
			chain_ok += 1
	_check("SUMMARY_D3_RPM_FROM_FILE_%s" % base, rpm_ok == rows.size(),
			"%d/%d rows: rpm_used_for_f1 == |spin_vel_after_integrate|*9.5493 (worst %s rpm)" % [
				rpm_ok, rows.size(), String.num(rpm_worst, 6)])
	_check("SUMMARY_D3_CHAIN_FROM_FILE_%s" % base, chain_ok == chain_pairs,
			"%d/%d pairs: spin_vel_before_integrate(t) == spin_vel_after_projection(t-1) (worst %s)" % [
				chain_ok, chain_pairs, String.num(chain_worst, 9)])


## The rows file has no free-text field yet, but the same guard applies.
func _check_rows(base: String) -> void:
	var path: String = "%s/%s_rows.csv" % [OUT_DIR, base]
	var parsed: Dictionary = _parse_file(path)
	if not parsed.get("ok", false):
		_check("ROWS_READABLE %s" % base, false, String(parsed.get("error", "?")))
		return
	var header: PackedStringArray = parsed["header"]
	var rows: Array = parsed["rows"]
	var bad: int = 0
	for row: PackedStringArray in rows:
		if row.size() != header.size():
			bad += 1
	_check("ROWS_WIDTH_%s" % base, bad == 0 and header.size() == 48,
			"header=%d cols, %d/%d rows match" % [header.size(), rows.size() - bad, rows.size()])


func _check_escaping() -> void:
	var cases: Array = [
		["plain", "plain"],
		["a,b", "\"a,b\""],
		["say \"hi\"", "\"say \"\"hi\"\"\""],
		["line\nbreak", "\"line\nbreak\""],
		["F2,F1,F3,F4", "\"F2,F1,F3,F4\""],
	]
	var ok: int = 0
	for c: Array in cases:
		if MH6ForceShadowExporter.csv_field(String(c[0])) == String(c[1]):
			ok += 1
	_check("ESCAPE_FIELDS", ok == cases.size(),
			"%d/%d synthetic fields escaped per RFC 4180" % [ok, cases.size()])
	var round_trip: Dictionary = _parse_text("a,b,c\n\"x,y\",\"p\"\"q\",z\n")
	var ok_trip: bool = round_trip.get("ok", false) \
			and (round_trip["rows"] as Array)[0] == PackedStringArray(["x,y", "p\"q", "z"])
	_check("ESCAPE_ROUND_TRIP", ok_trip,
			"parser recovered (x,y | p\"q | z)")


## --- minimal strict RFC 4180 reader -----------------------------------------
## Returns {ok, header, rows, error}. `#` comment lines before the header are
## skipped (the exporter writes a 7-line provenance block).
func _parse_file(path: String) -> Dictionary:
	if not FileAccess.file_exists(path):
		return {"ok": false, "error": "missing file %s (run capture_force_shadow.gd first)" % path}
	var file: FileAccess = FileAccess.open(path, FileAccess.READ)
	if file == null:
		return {"ok": false, "error": "cannot open %s" % path}
	var text: String = file.get_as_text()
	file.close()
	return _parse_text(text)


func _parse_text(text: String) -> Dictionary:
	var lines: PackedStringArray = text.split("\n")
	var records: Array = []
	for raw: String in lines:
		if raw.is_empty():
			continue
		if raw.begins_with("#"):
			continue
		records.append(raw)
	if records.is_empty():
		return {"ok": false, "error": "no records"}
	var header: PackedStringArray = _split_csv(records[0])
	var rows: Array = []
	for i: int in range(1, records.size()):
		rows.append(_split_csv(records[i]))
	return {"ok": true, "header": header, "rows": rows}


## Splits one logical CSV line honouring double quotes and doubled quotes.
## A malformed quote run returns the fields split naively, which then fails the
## width check downstream instead of being silently accepted.
func _split_csv(line: String) -> PackedStringArray:
	var fields: PackedStringArray = PackedStringArray()
	var current: String = ""
	var in_quotes: bool = false
	var i: int = 0
	var n: int = line.length()
	while i < n:
		var ch: String = line[i]
		if in_quotes:
			if ch == "\"":
				if i + 1 < n and line[i + 1] == "\"":
					current += "\""
					i += 2
					continue
				in_quotes = false
				i += 1
				continue
			current += ch
			i += 1
			continue
		if ch == "\"":
			in_quotes = true
			i += 1
			continue
		if ch == ",":
			fields.append(current)
			current = ""
			i += 1
			continue
		current += ch
		i += 1
	fields.append(current)
	return fields


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("CHECK OK   %s  %s" % [name, detail])
	else:
		_fails += 1
		print("CHECK FAIL %s  %s" % [name, detail])
