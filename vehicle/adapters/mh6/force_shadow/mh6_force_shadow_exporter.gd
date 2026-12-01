extends RefCounted
class_name MH6ForceShadowExporter

## Phase 2B-02 — CSV writer for the MH-6 force shadow capture.
##
## Writes two files per case:
##   <base>_rows.csv     one row per contribution (4 rows per physics frame)
##   <base>_summary.csv  one row per physics frame (accumulator totals)
##
## Write failures are reported through last_error and never thrown into the
## flight loop: a logging problem must not disturb physics.

const CONTRIB_COLUMNS := [
	"physics_tick", "evaluation_stage", "source_id", "status", "note",
	"force_world_x", "force_world_y", "force_world_z",
	"torque_world_x", "torque_world_y", "torque_world_z",
	"application_position_world_x", "application_position_world_y", "application_position_world_z",
	"center_of_mass_world_x", "center_of_mass_world_y", "center_of_mass_world_z",
	"lever_arm_world_x", "lever_arm_world_y", "lever_arm_world_z",
	"torque_from_force_x", "torque_from_force_y", "torque_from_force_z",
	"at_center_of_mass", "is_valid",
	# Phase 2B-02.1 D2 evidence, repeated per row so a rows-only analysis can see
	# the one-frame FCS lag without joining against the summary file.
	"fcs_drag_torque_source_tick", "f2_capture_tick", "drag_torque_consumed",
	"rpm", "reference_rpm", "collective", "rpm_factor", "base_lift", "induced_loss",
	"inflow_eff", "etl_factor", "lift_dir_x", "lift_dir_y", "lift_dir_z",
	"spin_direction", "drag_torque", "reaction_sign", "up_dir_x", "up_dir_y", "up_dir_z",
	"tail_eff", "air_speed", "drag_coeff",
]

const SUMMARY_COLUMNS := [
	"physics_tick", "contribution_count", "valid_count", "skipped_count", "rejected_count",
	"missing_count", "missing_sources",
	"force_sum_x", "force_sum_y", "force_sum_z",
	"torque_sum_x", "torque_sum_y", "torque_sum_z",
	"pure_torque_x", "pure_torque_y", "pure_torque_z",
	"torque_from_forces_x", "torque_from_forces_y", "torque_from_forces_z",
	"force_from_forces_x", "force_from_forces_y", "force_from_forces_z",
	"accumulator_torque_error",
	"center_of_mass_x", "center_of_mass_y", "center_of_mass_z",
	"body_origin_x", "body_origin_y", "body_origin_z",
	"is_complete",
	# Phase 2B-02.1 D2 evidence: which tick produced the drag torque the FCS
	# consumed, and the value it consumed (compare with f2 rows' drag_torque).
	"fcs_drag_torque_source_tick", "drag_torque_consumed", "f2_capture_tick",
	# Phase 2B-02.1 D3 evidence: the measured capture order plus the three spin
	# states of the frame and the rpm each force actually used.
	"stage_order",
	"spin_vel_before_integrate", "spin_vel_after_integrate", "spin_vel_after_projection",
	"rpm_used_for_f1", "rpm_used_for_f2", "rpm_used_for_f3",
]

var contributions_path: String = ""
var summary_path: String = ""
var rows_contributions: int = 0
var rows_summary: int = 0
var last_error: String = ""

var _contrib: FileAccess = null
var _summary: FileAccess = null


## Opens (truncating) both files under dir_path. Returns false on failure and
## leaves last_error populated; physics must continue regardless.
func open(dir_path: String, base_name: String, case_name: String, extra_header: Dictionary = {}) -> bool:
	last_error = ""
	rows_contributions = 0
	rows_summary = 0
	var absolute_dir: String = dir_path
	if not absolute_dir.begins_with("res://") and not absolute_dir.begins_with("user://") \
			and not absolute_dir.begins_with("/") and not absolute_dir.contains(":"):
		absolute_dir = "res://" + absolute_dir.trim_prefix("/")
	var dir_error: Error = DirAccess.make_dir_recursive_absolute(absolute_dir)
	if dir_error != OK and dir_error != ERR_ALREADY_EXISTS:
		last_error = "cannot create output directory %s (error %d)" % [absolute_dir, dir_error]
		return false
	contributions_path = absolute_dir.path_join("%s_rows.csv" % base_name)
	summary_path = absolute_dir.path_join("%s_summary.csv" % base_name)
	_contrib = FileAccess.open(contributions_path, FileAccess.WRITE)
	if _contrib == null:
		last_error = "cannot open %s (error %d)" % [contributions_path, FileAccess.get_open_error()]
		return false
	_summary = FileAccess.open(summary_path, FileAccess.WRITE)
	if _summary == null:
		last_error = "cannot open %s (error %d)" % [summary_path, FileAccess.get_open_error()]
		_contrib.close()
		_contrib = null
		return false
	var version: Dictionary = Engine.get_version_info()
	var header: PackedStringArray = [
		"# MH-6 force shadow capture (Phase 2B-02)",
		"# case=%s" % case_name,
		"# engine=%s" % String(version.get("string", "unknown")),
		"# physics_ticks_per_second=%d" % Engine.physics_ticks_per_second,
		"# units: metres, newtons, newton-metres, seconds; all vectors WORLD space",
		"# sample_timing: inside _integrate_forces(), after the original force was computed",
		"# sources: F1 main rotor thrust, F2 main rotor reaction torque, F3 tail rotor thrust, F4 fuselage drag",
	]
	for key: String in extra_header.keys():
		header.append("# %s=%s" % [key, str(extra_header[key])])
	_contrib.store_line("\n".join(header))
	_contrib.store_line(_csv_join(PackedStringArray(CONTRIB_COLUMNS)))
	_summary.store_line("\n".join(header))
	_summary.store_line(_csv_join(PackedStringArray(SUMMARY_COLUMNS)))
	return true


## Writes every record of the frame, then the frame summary. One flush per frame.
func write_frame(frame: MH6ForceShadowFrame) -> void:
	if _contrib == null or _summary == null or frame == null:
		return
	for i: int in frame.count:
		var r: MH6ForceShadowTypes.Record = frame.get_record(i)
		_contrib.store_line(_contribution_line(frame, r))
		rows_contributions += 1
	_summary.store_line(_summary_line(frame))
	rows_summary += 1
	_contrib.flush()
	_summary.flush()


func close() -> void:
	if _contrib != null:
		_contrib.flush()
		_contrib.close()
		_contrib = null
	if _summary != null:
		_summary.flush()
		_summary.close()
		_summary = null


func is_open() -> bool:
	return _contrib != null and _summary != null


func _num(value: float, digits: int = 6) -> String:
	## String.num() avoids the printf-style pitfalls (no %e in GDScript).
	if is_nan(value) or is_inf(value):
		return "nan"
	return String.num(value, digits)


func _vec(v: Vector3, digits: int = 6) -> PackedStringArray:
	return PackedStringArray([_num(v.x, digits), _num(v.y, digits), _num(v.z, digits)])


func _aux_float(record: MH6ForceShadowTypes.Record, key: String, fallback: float = 0.0) -> float:
	if not record.aux.has(key):
		return fallback
	return float(record.aux[key])


func _aux_vector(record: MH6ForceShadowTypes.Record, key: String) -> Vector3:
	if not record.aux.has(key):
		return Vector3.ZERO
	var value: Variant = record.aux[key]
	if value is Vector3:
		return value
	return Vector3.ZERO


func _contribution_line(frame: MH6ForceShadowFrame, r: MH6ForceShadowTypes.Record) -> String:
	var parts: PackedStringArray = PackedStringArray()
	parts.append(str(frame.tick))
	parts.append(String(r.stage_name()))
	parts.append(String(r.source_name()))
	parts.append(r.status_name())
	parts.append(String(r.note))
	parts.append_array(_vec(r.force_world))
	parts.append_array(_vec(r.torque_world))
	parts.append_array(_vec(r.application_position_world))
	parts.append_array(_vec(frame.center_of_mass_world))
	parts.append_array(_vec(r.lever_arm(frame.center_of_mass_world)))
	parts.append_array(_vec(r.torque_from_force(frame.center_of_mass_world)))
	parts.append("true" if r.at_center_of_mass else "false")
	parts.append("true" if r.is_valid() else "false")
	parts.append(str(frame.fcs_drag_torque_source_tick))
	parts.append(str(frame.f2_capture_tick))
	parts.append(_num(frame.drag_torque_consumed, 4))
	parts.append(_num(_aux_float(r, "rpm"), 4))
	parts.append(_num(_aux_float(r, "reference_rpm"), 4))
	parts.append(_num(_aux_float(r, "collective"), 6))
	parts.append(_num(_aux_float(r, "rpm_factor"), 6))
	parts.append(_num(_aux_float(r, "base_lift"), 4))
	parts.append(_num(_aux_float(r, "induced_loss"), 4))
	parts.append(_num(_aux_float(r, "inflow_eff"), 6))
	parts.append(_num(_aux_float(r, "etl_factor"), 6))
	parts.append_array(_vec(_aux_vector(r, "lift_dir"), 6))
	parts.append(_num(_aux_float(r, "spin_direction"), 3))
	parts.append(_num(_aux_float(r, "drag_torque"), 4))
	parts.append(_num(_aux_float(r, "reaction_sign"), 3))
	parts.append_array(_vec(_aux_vector(r, "up_dir"), 6))
	parts.append(_num(_aux_float(r, "tail_eff"), 6))
	parts.append(_num(_aux_float(r, "air_speed"), 6))
	parts.append(_num(_aux_float(r, "drag_coeff"), 4))
	return _csv_join(parts)


func _summary_line(frame: MH6ForceShadowFrame) -> String:
	var missing: PackedStringArray = PackedStringArray()
	for source: int in frame.missing_sources:
		missing.append(String(MH6ForceShadowTypes.source_name(source)))
	var parts: PackedStringArray = PackedStringArray()
	parts.append(str(frame.tick))
	parts.append(str(frame.count))
	parts.append(str(frame.valid_count))
	parts.append(str(frame.skipped_count))
	parts.append(str(frame.rejected_count))
	parts.append(str(frame.missing_sources.size()))
	parts.append("|".join(missing))
	parts.append_array(_vec(frame.force_sum_world))
	parts.append_array(_vec(frame.torque_sum_world))
	parts.append_array(_vec(frame.pure_torque_world))
	parts.append_array(_vec(frame.torque_from_forces_world))
	parts.append_array(_vec(frame.force_from_forces_world))
	parts.append(_num(frame.accumulator_torque_error()))
	parts.append_array(_vec(frame.center_of_mass_world))
	parts.append_array(_vec(frame.body_origin_world))
	parts.append("true" if frame.is_complete else "false")
	# Phase 2B-02.1 evidence columns (D2 then D3).
	parts.append(str(frame.fcs_drag_torque_source_tick))
	parts.append(_num(frame.drag_torque_consumed, 4))
	parts.append(str(frame.f2_capture_tick))
	parts.append(frame.stage_order)
	parts.append(_num(frame.spin_vel_before_integrate, 6))
	parts.append(_num(frame.spin_vel_after_integrate, 6))
	parts.append(_num(frame.spin_vel_after_projection, 6))
	parts.append(_num(frame.rpm_used_for_f1, 4))
	parts.append(_num(frame.rpm_used_for_f2, 4))
	parts.append(_num(frame.rpm_used_for_f3, 4))
	return _csv_join(parts)


## RFC 4180 field escaping. A field is quoted when it contains the delimiter, a
## double quote, CR or LF; embedded quotes are doubled. Without this a value like
## `stage_order = "F2,F1,F3,F4"` silently adds three columns and shifts every
## column after it (found in Phase 2B-02.2 review).
static func csv_field(value: String) -> String:
	if value.contains(",") or value.contains("\"") \
			or value.contains("\n") or value.contains("\r"):
		return "\"" + value.replace("\"", "\"\"") + "\""
	return value


## Escapes every field then joins with the delimiter.
static func _csv_join(parts: PackedStringArray) -> String:
	var escaped: PackedStringArray = PackedStringArray()
	escaped.resize(parts.size())
	for i: int in parts.size():
		escaped[i] = csv_field(parts[i])
	return ",".join(escaped)
