extends RefCounted
class_name MH6ForceShadowRecorder

## Phase 2B-02 — MH-6 shadow force recorder.
##
## WHAT IT IS
## A read-only sink that the existing MH-6 scripts push their ALREADY COMPUTED
## force / torque / application point into. It never recomputes a force, never
## touches a rigid body, never writes an input, and is null in normal play.
##
## WHAT IT DOES
##   1. begin_frame()  -> new MH6ForceShadowFrame + accumulator.begin_frame(com)
##   2. capture_*()    -> one ForceContribution per source, in call order
##   3. end_frame()    -> VehicleForceAccumulator totals + CSV (optional)
##
## WHAT IT MUST NOT DO
## No apply_force/apply_central_force/apply_to. No physics body access at all.
## See docs/vehicle_framework/MH6_FORCE_SHADOW_DATA_SCHEMA.md.
##
## Duplicate policy (audit item D1): aero_drag_torque_magnitude is consumed by
## both the F2 reaction torque and the FCS tail feed-forward. F2 is captured
## ONCE per frame; a second capture for the same source is REJECTED and counted.

var enabled: bool = true
var frame: MH6ForceShadowFrame = MH6ForceShadowFrame.new()
var accumulator: VehicleForceAccumulator = VehicleForceAccumulator.new()
var exporter: MH6ForceShadowExporter = null

var frames_captured: int = 0
var duplicate_rejected: int = 0
var skipped_records: int = 0
var last_error: String = ""

## Optional timing of the recorder's own work (begin..end of a frame). Disabled
## by default so a normal run pays nothing for it.
const TIMING_CAPACITY: int = 4096
var measure_timing: bool = false
var _timing_us: PackedFloat32Array = PackedFloat32Array()
var _timing_next: int = 0
var _timing_seen: int = 0
var _stamp_us: int = 0


func begin_frame(physics_tick: int, body_origin_world: Vector3, center_of_mass_world: Vector3,
		body_basis: Basis = Basis.IDENTITY,
		fcs_drag_torque_source_tick: int = -1,
		fcs_drag_torque_consumed: float = 0.0) -> void:
	frame.reset(physics_tick, body_origin_world, center_of_mass_world, body_basis)
	# D2: snapshot what the FCS read during _physics_process, before the rotors
	# overwrite the field in this frame's _integrate_forces().
	frame.fcs_drag_torque_source_tick = fcs_drag_torque_source_tick
	frame.drag_torque_consumed = fcs_drag_torque_consumed
	accumulator.begin_frame(center_of_mass_world)
	if measure_timing:
		_stamp_us = Time.get_ticks_usec()


## D3: records the spin state left by transmission.project_velocities(), i.e.
## the value the NEXT frame's integration starts from.
func note_projection(spin_vel_after_projection: float) -> void:
	frame.spin_vel_after_projection = spin_vel_after_projection


## Captures a force applied at a world point. `application_position_world` is an
## ABSOLUTE world position; never pass the engine's body-origin-relative offset.
func capture_force(
		source: int,
		stage: int,
		force_world: Vector3,
		application_position_world: Vector3,
		at_center_of_mass: bool = false,
		aux: Dictionary = {}) -> MH6ForceShadowTypes.Record:
	var record: MH6ForceShadowTypes.Record = _begin_record(source, stage)
	if record == null:
		return null
	if record.status == MH6ForceShadowTypes.Status.REJECTED:
		return record
	record.force_world = force_world
	# A central force acts AT the centre of mass by definition. Store the real
	# COM (not the body origin) so the exported lever arm is exactly zero and the
	# data does not need the at_center_of_mass flag to hide a bogus lever.
	record.application_position_world = (
			frame.center_of_mass_world if at_center_of_mass else application_position_world)
	record.at_center_of_mass = at_center_of_mass
	record.aux = aux
	if not force_world.is_finite():
		record.status = MH6ForceShadowTypes.Status.REJECTED
		record.note = &"non_finite_force"
		last_error = "non-finite force from source %s" % record.source_name()
		return record
	accumulator.add_force(
		record.force_world, record.torque_world, record.application_position_world,
		record.source_name(), record.at_center_of_mass)
	return record


## Captures a pure couple. The force is zero and the lever arm is disabled by
## contract, so application_position is set to the COM rather than a made-up point.
func capture_torque(
		source: int,
		stage: int,
		torque_world: Vector3,
		aux: Dictionary = {}) -> MH6ForceShadowTypes.Record:
	var record: MH6ForceShadowTypes.Record = _begin_record(source, stage)
	if record == null:
		return null
	if record.status == MH6ForceShadowTypes.Status.REJECTED:
		return record
	record.force_world = Vector3.ZERO
	record.torque_world = torque_world
	record.application_position_world = frame.center_of_mass_world
	record.at_center_of_mass = true
	record.aux = aux
	if not torque_world.is_finite():
		record.status = MH6ForceShadowTypes.Status.REJECTED
		record.note = &"non_finite_torque"
		last_error = "non-finite torque from source %s" % record.source_name()
		return record
	accumulator.add_force(
		record.force_world, record.torque_world, record.application_position_world,
		record.source_name(), record.at_center_of_mass)
	return record


## Records that a source existed but deliberately produced nothing this frame
## (for example the fuselage drag below its 0.2 m/s gate). Keeps the row count
## per frame stable and tells the difference between "zero" and "never asked".
func mark_skipped(source: int, stage: int, note: StringName) -> MH6ForceShadowTypes.Record:
	var record: MH6ForceShadowTypes.Record = _begin_record(source, stage)
	if record == null:
		return null
	record.status = MH6ForceShadowTypes.Status.SKIPPED
	record.note = note
	record.application_position_world = frame.center_of_mass_world
	record.at_center_of_mass = true
	skipped_records += 1
	return record


func end_frame() -> MH6ForceShadowFrame:
	if not enabled:
		return frame
	if frame.tick < 0:
		last_error = "end_frame() without begin_frame(); frame dropped"
		return frame
	frame.finalize(accumulator)
	frames_captured += 1
	if exporter != null:
		exporter.write_frame(frame)
	if measure_timing:
		_record_timing(float(Time.get_ticks_usec() - _stamp_us))
	return frame


func _record_timing(elapsed_us: float) -> void:
	if _timing_us.size() < TIMING_CAPACITY:
		_timing_us.append(elapsed_us)
	else:
		_timing_us[_timing_next] = elapsed_us
		_timing_next = (_timing_next + 1) % TIMING_CAPACITY
	_timing_seen += 1


## Returns {samples, seen, avg_us, p95_us, max_us}. P95 is computed on demand, so
## nothing is sorted during the frame.
func timing_stats() -> Dictionary:
	var n: int = _timing_us.size()
	if n == 0:
		return {"samples": 0, "seen": _timing_seen, "avg_us": 0.0, "p95_us": 0.0, "max_us": 0.0}
	var sorted: PackedFloat32Array = _timing_us.duplicate()
	sorted.sort()
	var total: float = 0.0
	for v: float in sorted:
		total += v
	return {
		"samples": n,
		"seen": _timing_seen,
		"avg_us": total / float(n),
		"p95_us": sorted[mini(int(ceil(float(n) * 0.95)), n - 1)],
		"max_us": sorted[n - 1],
	}


func reset_timing() -> void:
	_timing_us.clear()
	_timing_next = 0
	_timing_seen = 0


func reset_stats() -> void:
	frames_captured = 0
	duplicate_rejected = 0
	skipped_records = 0
	last_error = ""


func stats() -> Dictionary:
	return {
		"frames": frames_captured,
		"duplicates_rejected": duplicate_rejected,
		"skipped": skipped_records,
		"last_error": last_error,
		"export_rows": exporter.rows_contributions if exporter != null else 0,
	}


func force_sum_world() -> Vector3:
	return frame.force_sum_world


func torque_sum_world() -> Vector3:
	return frame.torque_sum_world


func _begin_record(source: int, stage: int) -> MH6ForceShadowTypes.Record:
	if not enabled or frame.tick < 0:
		return null
	# Measured capture order (D3 evidence): the caller cannot reorder this.
	frame.note_order(String(MH6ForceShadowTypes.source_name(source)))
	if frame.find(source) != null:
		duplicate_rejected += 1
		var rejected: MH6ForceShadowTypes.Record = frame.acquire()
		rejected.source = source
		rejected.stage = stage
		rejected.status = MH6ForceShadowTypes.Status.REJECTED
		rejected.note = &"duplicate_source_in_frame"
		last_error = "duplicate capture for %s" % MH6ForceShadowTypes.source_name(source)
		return rejected
	var record: MH6ForceShadowTypes.Record = frame.acquire()
	record.source = source
	record.stage = stage
	record.status = MH6ForceShadowTypes.Status.VALID
	return record
