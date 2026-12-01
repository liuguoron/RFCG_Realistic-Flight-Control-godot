extends SceneTree
## Phase 2B-03 soak test: 10 simulated minutes of MH-6 flight in ACCUMULATOR mode.
##
## Proves the production path holds up over time and allocates nothing per frame:
##   1. exactly one `apply_to()` per physics frame, for the whole run;
##   2. the contribution pool reaches a stable capacity and never grows again;
##   3. static memory does not creep (no per-frame allocation leak);
##   4. the frame cost stays in the 60 Hz budget (average and P95);
##   5. the aircraft still flies (altitude held, no NaN, contribution count sane).
##
## 10 minutes at 60 Hz is 36,000 physics frames. Headless with --fixed-fps 60 the
## frames run as fast as the CPU allows, so the wall-clock cost is a few tens of
## seconds, not ten minutes.
##
## Run: godot --headless --fixed-fps 60 --path . \
##        -s res://tests/vehicle_framework/force_ownership/verify_accumulator_soak.gd

const SOAK_FRAMES: int = 36000
const WARMUP_FRAMES: int = 600
const SAMPLE_EVERY: int = 600
const START_ALT: float = 400.0
const START_POS := Vector3(10.56204, START_ALT, 16.764647)

## 60 Hz budget in microseconds, and the P95 ceiling we accept for physics only.
const BUDGET_AVG_US: float = 16666.0
const BUDGET_P95_US: float = 16666.0
const MAX_MEMORY_GROWTH: float = 8.0 * 1024.0 * 1024.0

const LEVEL: String = "res://levels/mh6_little_bird_demo.tscn"


var _body: MMTHeliBody = null
var _rec: MH6ForceShadowRecorder = null
var _frame: int = 0
var _booted: bool = false
var _finished: bool = false
var _checks: int = 0
var _fails: int = 0

var _apps_start: int = 0
var _pool_start: int = 0
var _mem_start: int = 0
var _capacity_samples: Array[int] = []
var _frame_times_us: PackedFloat64Array = PackedFloat64Array()
var _last_stamp_us: int = 0
var _apply_mismatch: int = 0
var _last_apps: int = 0
var _count_min: int = 99
var _count_max: int = 0
var _foreign: int = 0
var _nan_frames: int = 0
var _min_alt: float = 1.0e9
var _max_alt: float = -1.0e9
var _peak_speed: float = 0.0


func _initialize() -> void:
	print("ACC_SOAK godot=%s" % Engine.get_version_info()["string"])
	print("ACC_SOAK frames=%d (%.1f simulated minutes at 60 Hz)" % [
		SOAK_FRAMES, float(SOAK_FRAMES) / 60.0 / 60.0])
	_boot()


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	if not _booted:
		# Boot aborted (a null node call) — fail loudly instead of spinning.
		push_error("ACC_SOAK boot did not complete")
		print("ACC_SOAK_RESULT FAIL boot")
		_finished = true
		return true
	var stamp: int = Time.get_ticks_usec()
	_frame += 1
	if _frame == 1:
		_last_stamp_us = stamp
		_apps_start = _body.force_accumulator.applications_total
		_pool_start = _body.force_accumulator.pool_capacity()
		_mem_start = int(Performance.get_monitor(Performance.MEMORY_STATIC))
		_last_apps = _apps_start
		return false

	# Frame cost: the interval between consecutive physics callbacks, i.e. one
	# full physics step including _integrate_forces() and the accumulator.
	if _frame > 2:
		_frame_times_us.append(float(stamp - _last_stamp_us))
	_last_stamp_us = stamp

	# Warm-up: the first frames build the level's physics/render caches (CSG
	# meshes, collision shapes, the first Jolt broadphase) and allocate several
	# megabytes once. Measure steady-state memory and frame cost after that,
	# otherwise the check reports cache warm-up as growth.
	if _frame == WARMUP_FRAMES:
		_mem_start = int(Performance.get_monitor(Performance.MEMORY_STATIC))
		_frame_times_us.clear()

	var acc: VehicleForceAccumulator = _body.force_accumulator
	var apps: int = acc.applications_total
	var delta_apps: int = apps - _last_apps
	if delta_apps != 1:
		_apply_mismatch += 1
	_last_apps = apps

	var count: int = _rec.frame.count
	_count_min = mini(_count_min, count)
	_count_max = maxi(_count_max, count)
	for i: int in _rec.frame.count:
		var rec: MH6ForceShadowTypes.Record = _rec.frame.get_record(i)
		if not MH6ForceShadowTypes.is_expected(rec.source):
			_foreign += 1

	if _frame % SAMPLE_EVERY == 0:
		_capacity_samples.append(acc.pool_capacity())
		print("ACC_SOAK_PROGRESS frame=%d apps=%d pool=%d" % [
			_frame, apps, acc.pool_capacity()])

	var state: PhysicsDirectBodyState3D = PhysicsServer3D.body_get_direct_state(_body.get_rid())
	if state != null:
		var p: Vector3 = state.transform.origin
		_min_alt = minf(_min_alt, p.y)
		_max_alt = maxf(_max_alt, p.y)
		_peak_speed = maxf(_peak_speed, state.linear_velocity.length())
		if is_nan(p.x) or is_nan(p.y) or is_nan(p.z):
			_nan_frames += 1

	if _frame >= SOAK_FRAMES:
		_report()
		_finished = true
	return _finished


func _boot() -> void:
	var scene: PackedScene = load(LEVEL) as PackedScene
	if scene == null:
		push_error("ACC_SOAK cannot load level")
		_finished = true
		return
	var level: Node3D = scene.instantiate() as Node3D
	get_root().add_child(level)
	_body = level.get_node("MMTHeliBody") as MMTHeliBody
	_body.global_transform = Transform3D(Basis.IDENTITY, START_POS)
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.gravity_scale = 1.0
	_body.can_sleep = false
	_body.sleeping = false
	_body.input_mixer.assist_policy = 0
	_body.input_mixer.mouse_uses_direct_collective = false
	_body.input_mixer.vertical_mode = 1
	_body.input_mixer.altitude.target_alt = START_ALT
	var ts: MMTTurboshaftComponent = _body.turboshaft
	ts.request_start()
	ts.run_state = MMTTurboshaftComponent.RunState.RUNNING
	ts.current_rpm = ts.target_rpm
	_spin_rotor(_body.main_rotor)
	_spin_rotor(_body.tail_rotor)
	_body.set_force_application_mode(MMTHeliBody.ForceApplicationMode.ACCUMULATOR)

	# The recorder is only used to READ the contribution count per frame; it is
	# not attached to an exporter, so no CSV is written (production mode).
	_rec = MH6ForceShadowRecorder.new()
	_rec.enabled = true
	_body.force_shadow = _rec
	_body.main_rotor.force_shadow = _rec
	_body.tail_rotor.force_shadow = _rec
	_booted = true
	print("ACC_SOAK_BOOT mode=ACCUMULATOR rotors=%s/%s" % [
		str(_body.main_rotor.rotor_rpm), str(_body.tail_rotor.rotor_rpm)])


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _report() -> void:
	var acc: VehicleForceAccumulator = _body.force_accumulator
	var apps: int = acc.applications_total - _apps_start
	var frames: int = _frame - 1
	var capacity_now: int = acc.pool_capacity()
	var capacity_peak: int = 0
	var monotonic: bool = true
	for i: int in _capacity_samples.size():
		capacity_peak = maxi(capacity_peak, _capacity_samples[i])
		if i > 0 and _capacity_samples[i] > _capacity_samples[i - 1]:
			monotonic = false
	var mem_end: int = int(Performance.get_monitor(Performance.MEMORY_STATIC))
	var mem_growth: float = float(mem_end - _mem_start)

	var avg_us: float = 0.0
	var p95_us: float = 0.0
	var max_us: float = 0.0
	if _frame_times_us.size() > 0:
		var total: float = 0.0
		for t: float in _frame_times_us:
			total += t
			max_us = maxf(max_us, t)
		avg_us = total / float(_frame_times_us.size())
		var sorted: PackedFloat64Array = _frame_times_us.duplicate()
		sorted.sort()
		p95_us = sorted[int(float(sorted.size() - 1) * 0.95)]

	print("ACC_SOAK_DONE frames=%d simulated=%.2f min" % [_frame, float(_frame) / 3600.0])
	print("ACC_SOAK_APP applications=%d frames=%d mismatch_frames=%d" % [
		apps, frames, _apply_mismatch])
	print("ACC_SOAK_POOL first=%d now=%d peak=%d samples=%s monotonic=%s" % [
		_pool_start, capacity_now, capacity_peak, str(_capacity_samples), str(monotonic)])
	print("ACC_SOAK_MEM start=%d end=%d growth=%s bytes" % [
		_mem_start, mem_end, String.num_scientific(mem_growth)])
	print("ACC_SOAK_PERF avg=%s us p95=%s us max=%s us" % [
		String.num_scientific(avg_us), String.num_scientific(p95_us),
		String.num_scientific(max_us)])
	print("ACC_SOAK_FLIGHT alt=[%.3f, %.3f] peak_speed=%.3f counts=[%d, %d]" % [
		_min_alt, _max_alt, _peak_speed, _count_min, _count_max])

	_check("RAN_ALL_FRAMES", _frame >= SOAK_FRAMES, "frames=%d" % _frame)
	_check("ONE_APPLICATION_PER_FRAME", _apply_mismatch == 0,
			"mismatched frames=%d" % _apply_mismatch)
	_check("APPLICATIONS_EQUAL_FRAMES", apps == frames,
			"applications=%d frames=%d" % [apps, frames])
	_check("POOL_CAPACITY_STABLE", monotonic and capacity_now == capacity_peak,
			"peak=%d now=%d samples=%s" % [capacity_peak, capacity_now,
				str(_capacity_samples)])
	_check("MEMORY_BOUNDED", mem_growth <= MAX_MEMORY_GROWTH,
			"growth=%s bytes limit=%s" % [String.num_scientific(mem_growth),
				_string_bytes(MAX_MEMORY_GROWTH)])
	_check("FRAME_BUDGET", avg_us <= BUDGET_AVG_US and p95_us <= BUDGET_P95_US,
			"avg=%s us p95=%s us budget=%s us" % [String.num_scientific(avg_us),
				String.num_scientific(p95_us), String.num_scientific(BUDGET_AVG_US)])
	_check("COUNT_STABLE", _count_min >= 3 and _count_max <= 4,
			"counts=[%d, %d]" % [_count_min, _count_max])
	_check("NO_FOREIGN_SOURCE", _foreign == 0, "foreign records=%d" % _foreign)
	_check("NO_NAN", _nan_frames == 0, "nan frames=%d" % _nan_frames)
	_check("ALTITUDE_HELD", absf(_max_alt - _min_alt) < 5.0,
			"alt=[%.3f, %.3f] span=%.3f m" % [_min_alt, _max_alt, _max_alt - _min_alt])

	print("ACC_SOAK checks=%d fails=%d" % [_checks, _fails])
	print("ACC_SOAK_RESULT %s" % ("PASS" if _fails == 0 else "FAIL"))


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("SOAK_%s %s -> %s" % [name, detail, "PASS" if ok else "FAIL"])


func _string_bytes(value: float) -> String:
	return "%.1f MB" % (value / (1024.0 * 1024.0))



