extends Node
class_name MH6VehicleAdapter

## Phase 2A - shadow integration node.
##
## Sits next to an untouched MMTHeliBody, samples its state and the pilot's
## intent once per physics frame, and (optionally) writes a Shadow CSV. It is
## a pure observer: no force, no torque, no transform write, no call back into
## the MH-6 chain. In the shipping game nothing creates one - it is only added
## by the Phase 2A harness.
##
## Ordering (Phase 2A patch): a whole frame of `_physics_process()` callbacks
## runs BEFORE the physics step, and `_integrate_forces()` only fires during
## that step. So `process_physics_priority = 100` places the sample after
## MMTHeliBody's input/FCS/actuator update but still BEFORE the step's
## integration. What it reads is therefore a PRE-STEP snapshot: the pose and
## velocity left by the previous step, plus the command the body has just
## queued for this step. Do not describe it as post-integration state - every
## force contribution in Phase 2B depends on knowing which instant it came from.
## The command and the state share one tick (`command.sequence == state.tick`).
##
## The harness may call `sample_once()` directly to pin the order even harder.

const LOG_DIR := "res://tests/vehicle_framework/output"
const LOG_COLUMNS: String = "tick,source_scheme,source_flight_mode,input_pitch,input_roll,input_yaw,input_collective,cmd_tx,cmd_ty,cmd_tz,cmd_rx,cmd_ry,cmd_rz,cmd_mode_request,cmd_precision,cmd_is_valid,map_outcome,map_reason,map_translation,map_rotation,map_precision,map_mode_request,map_assists,pos_x,pos_y,pos_z,quat_w,quat_x,quat_y,quat_z,vel_x,vel_y,vel_z,ang_x,ang_y,ang_z,speed,alt,alt_agl,alt_agl_valid,airspeed,airspeed_valid,ground_contact,ground_contact_valid,main_rpm,tail_rpm,eng_rpm"

@export var enable_shadow_log: bool = false
@export var log_file_name: String = "shadow.csv"
@export var log_every_frame: bool = true
## Per-frame timing costs one `Time.get_ticks_usec()` pair per sample. Turn it
## off for a shipping build; the ring keeps memory flat either way.
@export var profiling_enabled: bool = true

var body: MMTHeliBody
var controller: MMTHeliPlayerController
var motion_adapter: MH6MotionStateAdapter = MH6MotionStateAdapter.new()
var command_adapter: MH6CommandAdapter = MH6CommandAdapter.new()

## Physics-frame counter owned by the adapter (same value the state carries).
var tick: int = 0
## Number of rows written (0 when logging is off).
var log_rows: int = 0

var _log: FileAccess
## Fixed-capacity ring, so a long flight cannot grow this array without bound.
## 4096 samples cover 68 s at 60 Hz, plenty for avg/P95 and cheap to hold.
const TIMING_CAPACITY: int = 4096
var _timings_us: PackedFloat64Array = PackedFloat64Array()
var _timing_next: int = 0
var _timing_seen: int = 0


func _ready() -> void:
	# After the body (0) and the controller (0): same-tick data, never stale.
	process_physics_priority = 100


func _physics_process(_delta: float) -> void:
	sample_once()


## Binds to the live chain. Returns false when the body is unusable.
func bind(new_body: MMTHeliBody, new_controller: MMTHeliPlayerController) -> bool:
	body = new_body
	controller = new_controller
	var ok: bool = motion_adapter.bind(body)
	command_adapter.bind(new_controller, body.input_mixer if body != null else null)
	tick = 0
	if not ok:
		return false
	if enable_shadow_log:
		_open_log()
	return true


## One shadow sample. Safe to call from a test as well as from _physics_process.
func sample_once() -> void:
	var started: int = Time.get_ticks_usec()
	tick += 1
	motion_adapter.sample(tick)
	command_adapter.produce(tick)
	if profiling_enabled:
		_record_timing(float(Time.get_ticks_usec() - started))
	if _log != null and log_every_frame:
		_write_row()


## Append into the fixed ring, overwriting the oldest sample once full.
func _record_timing(us: float) -> void:
	_timing_seen += 1
	if _timings_us.size() < TIMING_CAPACITY:
		_timings_us.append(us)
		return
	_timings_us[_timing_next] = us
	_timing_next = (_timing_next + 1) % TIMING_CAPACITY


func get_motion_state() -> VehicleMotionState:
	return motion_adapter.state


func get_command() -> VehicleCommand:
	return command_adapter.command


func get_mapping() -> MH6AdapterTypes.CommandMapping:
	return command_adapter.mapping


func open_log(file_name: String = "") -> bool:
	if not file_name.is_empty():
		log_file_name = file_name
	enable_shadow_log = true
	return _open_log()


func close_log() -> void:
	if _log != null:
		_log.flush()
		_log.close()
		_log = null


func _open_log() -> bool:
	close_log()
	var dir_abs: String = ProjectSettings.globalize_path(LOG_DIR)
	if not DirAccess.dir_exists_absolute(dir_abs):
		var err: int = DirAccess.make_dir_recursive_absolute(dir_abs)
		if err != OK:
			push_warning("MH6VehicleAdapter: cannot create %s (err %d)" % [dir_abs, err])
			return false
	var path: String = "%s/%s" % [LOG_DIR, log_file_name]
	_log = FileAccess.open(path, FileAccess.WRITE)
	if _log == null:
		# Logging must never disturb the flight: report and keep flying.
		push_warning("MH6VehicleAdapter: cannot open %s (err %d)" % [
			path, FileAccess.get_open_error()])
		return false
	_log.store_line("# Phase 2A MH-6 shadow log - read-only observer")
	_log.store_line("# units: metres, m/s, rad/s, radians for quaternion, RPM")
	_log.store_line("# frame: world space, +Y up; quat = body->world orientation")
	_log.store_line("# alt = world Y (NOT AGL); alt_agl = radar height above surface, valid only when alt_agl_valid=1")
	_log.store_line("# ang_* = angular velocity in World space, rad/s (rigid-body property, no basis transform)")
	_log.store_line("# ground_contact = always 0 for MH-6: no contact sensor exists; ground_contact_valid=0 means UNKNOWN, not airborne")
	_log.store_line("# cmd_* = generic VehicleCommand (body-local intent, see MH6_SHADOW_DATA_SCHEMA.md)")
	_log.store_line("# map_<field> = FieldStatus of that command field: AVAILABLE / DERIVED / UNAVAILABLE / SEMANTIC_GAP")
	_log.store_line("# sample: PRE-STEP snapshot - after MMTHeliBody._physics_process, BEFORE this frame's physics step and _integrate_forces")
	_log.store_line(LOG_COLUMNS)
	log_rows = 0
	return true


func _write_row() -> void:
	var s: VehicleMotionState = motion_adapter.state
	var c: VehicleCommand = command_adapter.command
	var m: MH6AdapterTypes.CommandMapping = command_adapter.mapping
	var mode_name: String = "?"
	if body != null and body.input_mixer != null:
		mode_name = body.input_mixer.modes.mode_name()
	var scheme_name: String = "mouse" \
		if m.source_scheme == MMTHeliInputState.Scheme.MOUSE else "keyboard"
	var q: Quaternion = s.orientation
	_log.store_line("%d,%s,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%s,%.4f,%d,%s,%s,%s,%s,%s,%s,%s,%.5f,%.5f,%.5f,%.9f,%.9f,%.9f,%.9f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%d,%.4f,%d,%d,%d,%.2f,%.2f,%.2f" % [
		s.tick, scheme_name, mode_name,
		m.source_pitch_intent, m.source_roll_intent, m.source_yaw_intent,
		m.source_collective_intent,
		c.translation.x, c.translation.y, c.translation.z,
		c.rotation.x, c.rotation.y, c.rotation.z,
		String(c.mode_request) if c.mode_request != &"" else "-",
		c.precision, 1 if c.is_valid else 0,
		MH6AdapterTypes.outcome_name(m.outcome),
		m.reason.replace(",", ";") if not m.reason.is_empty() else "-",
		MH6AdapterTypes.status_name(m.translation_status),
		MH6AdapterTypes.status_name(m.rotation_status),
		MH6AdapterTypes.status_name(m.precision_status),
		MH6AdapterTypes.status_name(m.mode_request_status),
		MH6AdapterTypes.status_name(m.assists_status),
		s.position.x, s.position.y, s.position.z,
		q.w, q.x, q.y, q.z,
		s.linear_velocity.x, s.linear_velocity.y, s.linear_velocity.z,
		s.angular_velocity.x, s.angular_velocity.y, s.angular_velocity.z,
		s.speed, s.altitude,
		motion_adapter.altitude_agl, 1 if motion_adapter.altitude_agl_valid else 0,
		s.airspeed, 1 if s.airspeed_valid else 0,
		1 if s.ground_contact else 0,
		1 if s.ground_contact_valid else 0,
		motion_adapter.main_rotor_rpm(), motion_adapter.tail_rotor_rpm(),
		motion_adapter.engine_rpm(),
	])
	log_rows += 1
	if log_rows % 120 == 0:
		_log.flush()


## avg / p95 / max of the per-frame adapter cost, in microseconds.
## `samples` is the retained window (<= TIMING_CAPACITY), `seen` the lifetime
## count - a caller can tell "flew 2 s" from "flew 2 h, window is full".
func timing_stats() -> Dictionary:
	if _timings_us.is_empty():
		return {"count": 0, "seen": _timing_seen, "samples": 0,
			"capacity": TIMING_CAPACITY, "avg_us": 0.0, "p95_us": 0.0, "max_us": 0.0}
	var sorted: PackedFloat64Array = _timings_us.duplicate()
	sorted.sort()
	var total: float = 0.0
	for v: float in _timings_us:
		total += v
	var idx: int = clampi(int(round(float(sorted.size() - 1) * 0.95)), 0, sorted.size() - 1)
	return {
		"count": _timings_us.size(),
		"seen": _timing_seen,
		"samples": _timings_us.size(),
		"capacity": TIMING_CAPACITY,
		"avg_us": total / float(_timings_us.size()),
		"p95_us": sorted[idx],
		"max_us": sorted[sorted.size() - 1],
	}


func reset_timings() -> void:
	_timings_us.clear()
	_timing_next = 0
	_timing_seen = 0


func describe() -> String:
	return "MH6VehicleAdapter tick=%d rows=%d %s | %s" % [
		tick, log_rows, motion_adapter.describe(), command_adapter.describe()]


func _notification(what: int) -> void:
	if what == NOTIFICATION_PREDELETE or what == NOTIFICATION_EXIT_TREE:
		close_log()
