extends RefCounted
class_name MH6ForceShadowFrame

## Phase 2B-02 — one physics frame worth of shadow force capture.
##
## Owns the records (reused, never re-allocated per frame) and the derived
## totals. It is a pure data container: it never touches a rigid body.
##
## Totals come from two independent paths so they can be cross-checked:
##   force_sum_world / torque_sum_world      <- VehicleForceAccumulator
##   *_from_forces_world / pure_torque_world <- plain sums over the records
## AC07 requires these to agree.

var tick: int = -1
var body_origin_world: Vector3 = Vector3.ZERO
var body_basis: Basis = Basis.IDENTITY
var center_of_mass_world: Vector3 = Vector3.ZERO

## Active records; index i is a MH6ForceShadowTypes.Record. `count` is authoritative.
var records: Array = []
var count: int = 0

var force_sum_world: Vector3 = Vector3.ZERO
var torque_sum_world: Vector3 = Vector3.ZERO
var force_from_forces_world: Vector3 = Vector3.ZERO
var pure_torque_world: Vector3 = Vector3.ZERO
var torque_from_forces_world: Vector3 = Vector3.ZERO

var valid_count: int = 0
var skipped_count: int = 0
var rejected_count: int = 0

## Sources expected on an MH-6 that produced no record at all this frame.
var missing_sources: Array[int] = []
var is_complete: bool = false

# --- Phase 2B-02.1 timing / staging evidence (D2, D3) ------------------------
# D2: the FCS reads `aero_drag_torque_magnitude` during _physics_process, i.e.
# the value written by the PREVIOUS _integrate_forces(). These two fields carry
# that value and the tick that produced it, captured before the rotors overwrite
# it, so the one-frame lag is visible in the data instead of only in prose.
var fcs_drag_torque_source_tick: int = -1
var drag_torque_consumed: float = 0.0
# D3: which frame actually captured F2 (proves F2 and the FCS read different
# values of the same rotor field).
var f2_capture_tick: int = -1
# D3: the three spin states of the frame and the rpm each force actually used.
var spin_vel_before_integrate: float = NAN
var spin_vel_after_integrate: float = NAN
var spin_vel_after_projection: float = NAN
var rpm_used_for_f1: float = 0.0
var rpm_used_for_f2: float = 0.0
var rpm_used_for_f3: float = 0.0
# Order in which the sources were captured inside this frame, e.g. "F2,F1,F3,F4".
# It is measured, not assumed: it proves F1/F3 were captured before the
# transmission projection and F4 after it.
var stage_order: String = ""


func reset(new_tick: int, new_body_origin: Vector3, new_center_of_mass: Vector3,
		new_body_basis: Basis = Basis.IDENTITY) -> void:
	tick = new_tick
	body_origin_world = new_body_origin
	body_basis = new_body_basis
	center_of_mass_world = new_center_of_mass
	count = 0
	force_sum_world = Vector3.ZERO
	torque_sum_world = Vector3.ZERO
	force_from_forces_world = Vector3.ZERO
	pure_torque_world = Vector3.ZERO
	torque_from_forces_world = Vector3.ZERO
	valid_count = 0
	skipped_count = 0
	rejected_count = 0
	missing_sources.clear()
	is_complete = false
	fcs_drag_torque_source_tick = -1
	drag_torque_consumed = 0.0
	f2_capture_tick = -1
	spin_vel_before_integrate = NAN
	spin_vel_after_integrate = NAN
	spin_vel_after_projection = NAN
	rpm_used_for_f1 = 0.0
	rpm_used_for_f2 = 0.0
	rpm_used_for_f3 = 0.0
	stage_order = ""
	for i: int in records.size():
		var r: MH6ForceShadowTypes.Record = records[i]
		r.reset()


## Appends a source short name ("F1".."F4") to the measured capture order.
func note_order(source_name: String) -> void:
	var short: String = source_name.get_slice("_", 0)
	stage_order = short if stage_order.is_empty() else stage_order + "," + short


## Returns a cleared record ready to be filled. The caller owns it for the frame.
func acquire() -> MH6ForceShadowTypes.Record:
	if count >= records.size():
		records.append(MH6ForceShadowTypes.Record.new())
	var record: MH6ForceShadowTypes.Record = records[count]
	record.reset()
	count += 1
	return record


func get_record(index: int) -> MH6ForceShadowTypes.Record:
	if index < 0 or index >= count:
		return null
	return records[index]


## First record for a source, or null. Used for duplicate detection and tests.
func find(source: int) -> MH6ForceShadowTypes.Record:
	for i: int in count:
		var r: MH6ForceShadowTypes.Record = records[i]
		if r.source == source:
			return r
	return null


func has_source(source: int) -> bool:
	return find(source) != null


## Derives every total and completeness flag. Call once per frame, at the very
## end of the body's _integrate_forces(), after all sources have reported.
func finalize(accumulator: VehicleForceAccumulator) -> void:
	var force_plain: Vector3 = Vector3.ZERO
	var torque_plain: Vector3 = Vector3.ZERO
	var pure: Vector3 = Vector3.ZERO
	valid_count = 0
	skipped_count = 0
	rejected_count = 0
	for i: int in count:
		var r: MH6ForceShadowTypes.Record = records[i]
		match r.status:
			MH6ForceShadowTypes.Status.VALID:
				valid_count += 1
				force_plain += r.force_world
				pure += r.torque_world
				torque_plain += r.torque_from_force(center_of_mass_world)
			MH6ForceShadowTypes.Status.SKIPPED:
				skipped_count += 1
			_:
				rejected_count += 1
	force_from_forces_world = force_plain
	pure_torque_world = pure
	torque_from_forces_world = torque_plain
	if accumulator != null:
		force_sum_world = accumulator.total_force_world()
		torque_sum_world = accumulator.total_torque_world()
	missing_sources.clear()
	for source: int in MH6ForceShadowTypes.SOURCE_COUNT:
		if not has_source(source):
			missing_sources.append(source)
	is_complete = missing_sources.is_empty()
	# D3 evidence: the rpm each force actually used, read straight from the
	# records (F1/F3 store the post-integration rpm, F2 stores the rpm that
	# produced the drag torque it was derived from).
	var f1: MH6ForceShadowTypes.Record = find(MH6ForceShadowTypes.Source.MAIN_ROTOR_THRUST)
	if f1 != null:
		rpm_used_for_f1 = f1.aux_float(&"rpm")
		spin_vel_before_integrate = f1.aux_float(&"spin_vel_before", NAN)
		spin_vel_after_integrate = f1.aux_float(&"spin_vel_after", NAN)
	var f2: MH6ForceShadowTypes.Record = find(MH6ForceShadowTypes.Source.MAIN_ROTOR_REACTION)
	if f2 != null:
		f2_capture_tick = tick
		rpm_used_for_f2 = f2.aux_float(&"rpm_basis")
	var f3: MH6ForceShadowTypes.Record = find(MH6ForceShadowTypes.Source.TAIL_ROTOR_THRUST)
	if f3 != null:
		rpm_used_for_f3 = f3.aux_float(&"rpm")


## Torque the accumulator reports minus the plain sum. Should be ~0.
func accumulator_torque_error() -> float:
	return (torque_sum_world - (pure_torque_world + torque_from_forces_world)).length()


func describe() -> String:
	var parts: PackedStringArray = []
	for i: int in count:
		var r: MH6ForceShadowTypes.Record = records[i]
		parts.append("%s:%s|F=%.2f|T=%.2f" % [r.source_name(), r.status_name(), r.force_world.length(), r.torque_world.length()])
	return "tick=%d com=(%.3f, %.3f, %.3f) %s" % [
		tick, center_of_mass_world.x, center_of_mass_world.y, center_of_mass_world.z, ", ".join(parts),
	]
