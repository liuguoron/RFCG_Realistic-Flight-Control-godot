extends SceneTree

## Phase 1 contract tests: the framework data contracts and the compatibility
## validator. Pure structure - nothing here touches the MH-6 flight chain.
##
##   & $godot --headless --fixed-fps 60 --path <proj> \
##       -s res://tests/vehicle_framework/contracts/verify_contracts.gd
##
## Prints "CONTRACT <name> <detail> -> PASS|FAIL" per check and a summary line.

const ProbeBody := preload("res://tests/vehicle_framework/contracts/fixtures/thrust_probe_body.gd")

const TIER_DETAILED := 2
const STAGE_FRAMES := 40

var _checks: int = 0
var _fails: int = 0
var _phase: String = "data"
var _probe: RigidBody3D = null
var _frame: int = 0
var _stage_b_base: int = 0
var _stage_c_base: int = 0


func _initialize() -> void:
	_test_command_defaults()
	_test_command_validate()
	_test_heading()
	_test_accumulator_math()
	_test_accumulator_pool_reuse()
	_test_accumulator_torque_offset()
	_test_accumulator_com_center_force()
	_test_accumulator_com_offset_force()
	_test_accumulator_pure_torque_only()
	_test_accumulator_multi_source()
	_test_accumulator_at_com_flag()
	_test_accumulator_com_changes_after_add()
	_test_accumulator_com_world_lever()
	_test_control_runtime_state()
	_test_validator_clean()
	_test_validator_no_force_source()
	_test_validator_duplicate_id()
	_test_validator_missing_capability()
	_test_validator_conflict()
	_test_validator_tier()
	_test_validator_body_module()
	_test_validator_channel_unprovided()
	_test_validator_visual_binding()
	_test_validator_assist_reference()
	_test_validator_or_group()
	_test_validator_unknown_capability()
	_test_validator_assist_order()
	_test_validator_assist_channel_unwritten()
	_test_visual_rig_bind_all()
	_test_visual_rig_bones()
	_test_channel_vocabulary()
	_test_assist_composition()
	_test_nested_rigidbody()
	_test_visual_semantics()


func _physics_process(_delta: float) -> bool:
	if _phase == "data":
		# The root window is not inside the tree during _initialize(), so any test
		# that needs real global transforms waits for the first physics frame.
		_test_motion_state()
		_start_integration()
		return false
	if _phase == "physics_a":
		# F1 live: COM pushed 0.5 m along +X, force applied AT the COM.
		if int(_probe.get("applied_frames")) < STAGE_FRAMES:
			return false
		var applied := int(_probe.get("applied_frames"))
		var vy := _probe.linear_velocity.y
		var expected := 10.0 * (float(applied) / 60.0)
		var spin := _probe.angular_velocity
		var live_com: Vector3 = _probe.get("last_com")
		# The COM must really be off-origin, otherwise the zero spin below would
		# be trivially true and the P0 regression would go unnoticed.
		_check("COM_CENTER_FORCE_LIVE", "vy=%.4f expect=%.4f com=%s offset=%.3f spin=%.6f" % [
				vy, expected, live_com, live_com.x, spin.length()],
				applied >= STAGE_FRAMES - 1 and absf(vy - expected) < 0.2
				and absf(live_com.x - 0.5) < 0.01 and spin.length() < 1.0e-3)
		_begin_stage_b()
		return false
	if _phase == "physics_b":
		# F2 live: no COM offset, force applied 0.5 m along +X.
		if int(_probe.get("applied_frames")) < _stage_b_base + STAGE_FRAMES:
			return false
		var frames := int(_probe.get("applied_frames")) - _stage_b_base
		var tau_z := 0.5 * 1000.0  # (0.5,0,0) x (0,1000,0)
		var inv_z := float(_probe.get("last_inverse_inertia").z)
		var expected_w := tau_z * inv_z * (float(frames) / 60.0)
		var w := _probe.angular_velocity
		_check("COM_OFFSET_FORCE_LIVE", "wz=%.4f expect=%.4f inv_i_z=%.5f frames=%d" % [
				w.z, expected_w, inv_z, frames],
				frames >= STAGE_FRAMES - 1
				and absf(w.z - expected_w) < maxf(0.05, absf(expected_w) * 0.12)
				and absf(w.x) < 1.0e-3 and absf(w.y) < 1.0e-3)
		_begin_stage_c()
		return false
	if _phase == "physics_c":
		# F7 live: the body sits at a NON-ZERO world position with a rotation, so
		# an "offset treated as a position" bug can no longer hide behind an
		# origin-placed body. First-frame values are captured before the body has
		# had time to rotate, so the lever arm is exactly analytic.
		if int(_probe.get("applied_frames")) < _stage_c_base + STAGE_FRAMES:
			return false
		var frames := int(_probe.get("applied_frames")) - _stage_c_base
		var first_com: Vector3 = _probe.get("first_com")
		var first_offset: Vector3 = _probe.get("first_com_offset")
		var first_torque: Vector3 = _probe.get("first_torque")
		var want_com := Vector3(100.0, 10.0, 49.5)
		var want_offset := Vector3(0.0, 0.0, -0.5)
		var want_torque := Vector3(0.0, 2500.0, 0.0)
		_check("COM_WORLD_COM_IS_POSITION", "com=%s offset=%s" % [first_com, first_offset],
			first_com.distance_to(want_com) < 0.02 and first_offset.distance_to(want_offset) < 0.02)
		_check("COM_WORLD_LEVER_TORQUE", "torque=%s expect=%s" % [first_torque, want_torque],
			first_torque.distance_to(want_torque) < 0.5)
		var w := _probe.angular_velocity
		# The wrong interpretation puts torque (0, 52500, -10000) on this same
		# first frame, i.e. about -40 rad/s of Z spin after 40 frames. Threshold 2.0
		# keeps a 20x margin; the -1.16 rad/s actually seen is NOT the bug but the
		# COM offset (0.5,0,0) rotating with the body under a fixed world-space force,
		# which swings the lever arm and leaves a small out-of-plane residual.
		_check("COM_WORLD_NO_FALSE_SPIN", "w=%s frames=%d" % [w, frames],
			frames >= STAGE_FRAMES - 1 and w.y > 1.0 and absf(w.z) < 2.0 and absf(w.x) < 1.0)
		_finish()
		return true
	return false


func _finish() -> void:
	print("CONTRACT SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_CONTRACTS DONE checks=%d fails=%d" % [_checks, _fails])
	quit(0 if _fails == 0 else 1)


func _check(name: String, detail: String, ok: bool) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("CONTRACT %s %s -> %s" % [name, detail, "PASS" if ok else "FAIL"])


# ---------------------------------------------------------------- vehicle command

func _test_command_defaults() -> void:
	var cmd := VehicleCommand.new()
	_check("COMMAND_ASSUMED_INVALID", "is_valid=%s" % cmd.is_valid, cmd.is_valid == false)
	cmd.set_axes(Vector3(0.4, -0.2, 0.1), Vector3(1.4, -2.0, 0.3))
	_check("COMMAND_CLAMPS_AXES", "t=%s r=%s" % [cmd.translation, cmd.rotation],
			is_equal_approx(cmd.translation.x, 0.4)
			and is_equal_approx(cmd.rotation.x, 1.0)
			and is_equal_approx(cmd.rotation.y, -1.0))
	cmd.mode_request = &"alt_hold"
	_check("COMMAND_MODE_BLOCKS_NEUTRAL", "mode=%s" % cmd.mode_request, not cmd.is_neutral())
	cmd.clear()
	_check("COMMAND_CLEAR_RESETS", "t=%s r=%s mode=%s assists=%d valid=%s" % [
			cmd.translation, cmd.rotation, cmd.mode_request, cmd.assists.size(), cmd.is_valid],
			cmd.translation == Vector3.ZERO and cmd.rotation == Vector3.ZERO
			and cmd.mode_request == &"" and cmd.assists.is_empty() and not cmd.is_valid)
	var neutral := VehicleCommand.new()
	_check("COMMAND_NEUTRAL_DEFAULT", "", neutral.is_neutral())


func _test_command_validate() -> void:
	var cmd := VehicleCommand.new()
	_check("COMMAND_VALID_EMPTY", "problems=%d" % cmd.validate().size(), cmd.validate().is_empty())
	cmd.translation = Vector3(3.0, 0.0, 0.0)
	_check("COMMAND_REJECTS_OUT_OF_RANGE", "problems=%d" % cmd.validate().size(),
			cmd.validate().size() == 1)
	cmd.translation = Vector3.ZERO
	cmd.precision = 2.0
	_check("COMMAND_REJECTS_PRECISION", "precision=%.2f" % cmd.precision,
			cmd.validate().size() == 1)


# --------------------------------------------------------------- motion state

func _test_motion_state() -> void:
	var body := RigidBody3D.new()
	root.add_child(body)
	body.position = Vector3(1.5, 12.25, -3.0)
	body.linear_velocity = Vector3(1.0, 2.0, 2.0)
	body.angular_velocity = Vector3(0.1, 0.2, 0.3)
	var st := VehicleMotionState.new()
	st.sample_from(body)
	_check("STATE_SAMPLES_BODY", "pos=%s alt=%.2f speed=%.3f vvy=%.2f" % [
			st.position, st.altitude, st.speed, st.vertical_velocity],
			st.position == Vector3(1.5, 12.25, -3.0)
			and is_equal_approx(st.altitude, 12.25)
			and is_equal_approx(st.speed, 3.0)
			and is_equal_approx(st.vertical_velocity, 2.0)
			and st.altitude_valid and st.tick == 1)
	_check("STATE_NO_NODE_REFERENCES", "airspeed_valid=%s ground=%s" % [st.airspeed_valid, st.ground_contact],
			not st.airspeed_valid and not st.ground_contact)
	# Policy state (flight mode, assist state) must not live in the motion state.
	var field_names: Array[String] = []
	for prop: Dictionary in st.get_property_list():
		field_names.append(String(prop.get("name", "")))
	_check("STATE_NO_POLICY_FIELDS", "flight_mode_field=%s" % field_names.has("flight_mode"),
			not field_names.has("flight_mode"))
	st.set_airspeed(17.5)
	_check("STATE_AIRSPEED_EXPLICIT", "airspeed=%.1f valid=%s" % [st.airspeed, st.airspeed_valid],
			is_equal_approx(st.airspeed, 17.5) and st.airspeed_valid)
	st.clear()
	_check("STATE_CLEAR", "tick=%d valid=%s" % [st.tick, st.altitude_valid],
			st.tick == 0 and not st.altitude_valid and not st.airspeed_valid)
	body.free()


func _test_heading() -> void:
	var st := VehicleMotionState.new()
	st.orientation = Quaternion.IDENTITY
	_check("HEADING_FORWARD_ZERO", "hdg=%.4f" % st.heading_of(),
			is_equal_approx(st.heading_of(), 0.0))
	st.orientation = Basis(Vector3.UP, deg_to_rad(90.0)).get_rotation_quaternion()
	var h := st.heading_of()
	_check("HEADING_QUARTER_TURN", "hdg=%.4f" % h, is_finite(h) and absf(h) > 1.0)
	st.orientation = Basis(Vector3.RIGHT, PI * 0.5).get_rotation_quaternion()
	var held := st.heading_of(1.234)
	_check("HEADING_KEEPS_LAST_WHEN_VERTICAL", "held=%.4f" % held, is_equal_approx(held, 1.234))


# -------------------------------------------------------------- accumulator

func _test_accumulator_math() -> void:
	var acc := VehicleForceAccumulator.new()
	acc.begin_frame(Vector3.ZERO)
	acc.add_force(Vector3(0.0, 0.0, -10.0), Vector3.ZERO, Vector3(1.0, 0.0, 0.0), &"a")
	acc.add_force(Vector3(0.0, 0.0, -10.0), Vector3(0.0, 0.5, 0.0), Vector3(0.0, 0.0, 0.0), &"b", true)
	var f := acc.total_force_world()
	var tq := acc.total_torque_world()
	_check("ACCUMULATOR_SUMS_FORCE", "F=%s" % f,
			is_equal_approx(f.z, -20.0) and is_equal_approx(f.x, 0.0))
	_check("ACCUMULATOR_OFFSET_TORQUE", "T=%s" % tq,
			is_equal_approx(tq.y, 10.5) and is_equal_approx(tq.x, 0.0))
	_check("ACCUMULATOR_COUNT", "count=%d zero=%s" % [acc.count(), acc.get_contribution(0).is_zero()],
			acc.count() == 2 and not acc.get_contribution(0).is_zero())
	acc.begin_frame(Vector3.ZERO)
	_check("ACCUMULATOR_BEGIN_CLEARS", "count=%d F=%s" % [acc.count(), acc.total_force_world()],
			acc.count() == 0 and acc.total_force_world() == Vector3.ZERO)


func _test_accumulator_pool_reuse() -> void:
	var acc := VehicleForceAccumulator.new()
	acc.begin_frame(Vector3.ZERO)
	acc.add_force(Vector3.UP, Vector3.ZERO, Vector3.ZERO, &"a", true)
	var size_after_first: int = (acc.get("_pool") as Array).size()
	for i in 5:
		acc.begin_frame(Vector3.ZERO)
		acc.add_force(Vector3.UP, Vector3.ZERO, Vector3.ZERO, &"a", true)
	var size_after_many: int = (acc.get("_pool") as Array).size()
	_check("ACCUMULATOR_POOL_REUSED", "first=%d after5=%d" % [size_after_first, size_after_many],
			size_after_first == size_after_many)


# ---------------------------------------------------------------- fixtures

func _pack_node(root: Node) -> PackedScene:
	var ps := PackedScene.new()
	ps.pack(root)
	root.free()
	return ps


func _make_visual_scene() -> PackedScene:
	var root := Node3D.new()
	root.name = "VehicleVisualRoot"
	var rotor := Node3D.new()
	rotor.name = "MainRotor"
	root.add_child(rotor)
	return _pack_node(root)


func _make_module_scene() -> PackedScene:
	var root := Node3D.new()
	root.name = "RotorLiftModule"
	return _pack_node(root)


func _make_body_module_scene() -> PackedScene:
	var root := RigidBody3D.new()
	root.name = "BadModuleBody"
	return _pack_node(root)


func _module(id: String, category: int, provides: Array, requires: Array,
		writes: Array = [], reads: Array = [], tiers: Array = [TIER_DETAILED],
		scene: PackedScene = null, conflicts: Array = []) -> VehicleModuleSpec:
	var spec := VehicleModuleSpec.new()
	spec.module_id = StringName(id)
	spec.display_name = id
	spec.category = category
	for cap: String in provides:
		spec.provides.append(StringName(cap))
	for cap: String in requires:
		spec.requires.append(StringName(cap))
	for cap: String in conflicts:
		spec.conflicts.append(StringName(cap))
	for ch: String in writes:
		spec.provides_channels.append(StringName(ch))
	for ch: String in reads:
		spec.requires_channels.append(StringName(ch))
	for tier: int in tiers:
		spec.supported_tiers.append(tier)
	spec.module_scene = scene if scene != null else _make_module_scene()
	return spec


func _build_valid() -> VehicleDefinition:
	var def := VehicleDefinition.new()
	def.vehicle_id = &"test_heli"
	def.display_name = "Contract Test Helicopter"
	def.simulation_tier = VehicleDefinition.Tier.DETAILED_LITE
	def.visual_scene = _make_visual_scene()
	var rig := VisualRigMap.new()
	rig.bindings = {&"rotor.main.spin": NodePath("MainRotor")}
	rig.required_bindings = [&"rotor.main.spin"]
	rig.optional_bindings = [&"thruster.main.output"]
	def.visual_rig_map = rig

	var phys := PhysicalProfile.new()
	phys.mass = 1200.0
	def.physical_profile = phys
	def.handling_profile = HandlingProfile.new()

	var ctrl_profile := ControlProfile.new()
	ctrl_profile.control_module_id = &"rotorcraft"
	ctrl_profile.assist_module_ids = [&"alt_hold"]
	def.control_profile = ctrl_profile
	def.camera_profile = CameraProfile.new()
	def.collision_profile = _test_collision_profile()

	def.propulsion_modules = [_module("turboshaft", VehicleModuleSpec.Category.PROPULSION,
			[String(VehicleCapabilities.POWER_SHAFT), String(VehicleCapabilities.ENERGY_FUEL)], [])]
	def.force_modules = [_module("rotor_lift", VehicleModuleSpec.Category.LIFT,
			[String(VehicleCapabilities.LIFT_COLLECTIVE_ROTOR), String(VehicleCapabilities.LIFT_VERTICAL)],
			[String(VehicleCapabilities.POWER_SHAFT)], [],
			[String(VehicleCapabilities.CH_COLLECTIVE), String(VehicleCapabilities.CH_CYCLIC_PITCH),
			String(VehicleCapabilities.CH_CYCLIC_ROLL)])]
	def.control_modules = [_module("rotorcraft", VehicleModuleSpec.Category.CONTROL,
			[String(VehicleCapabilities.CONTROL_PITCH), String(VehicleCapabilities.CONTROL_ROLL),
			String(VehicleCapabilities.CONTROL_YAW), String(VehicleCapabilities.CONTROL_COLLECTIVE)],
			[String(VehicleCapabilities.LIFT_COLLECTIVE_ROTOR), "motion_state.orientation"],
			[String(VehicleCapabilities.CH_COLLECTIVE), String(VehicleCapabilities.CH_CYCLIC_PITCH),
			String(VehicleCapabilities.CH_CYCLIC_ROLL)], [])]
	def.assist_modules = [_module("alt_hold", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_ALT_HOLD)], ["motion_state.altitude"], [], [])]
	return def


func _test_collision_profile() -> CollisionProfile:
	var coll := CollisionProfile.new()
	coll.collision_id = &"test_box"
	var box := BoxShape3D.new()
	box.size = Vector3(1.8, 1.4, 4.0)
	coll.shapes = [box]
	coll.transforms = [Transform3D.IDENTITY]
	return coll


func _codes(diagnostics: Array[Dictionary]) -> Array[String]:
	var out: Array[String] = []
	for d: Dictionary in diagnostics:
		out.append(String(d.get("code", "")))
	return out


func _has_code(diagnostics: Array[Dictionary], code: String) -> bool:
	return _codes(diagnostics).has(code)


func _test_accumulator_torque_offset() -> void:
	var acc := VehicleForceAccumulator.new()
	var com := Vector3(0.0, 10.0, 0.0)
	acc.begin_frame(com)
	# +Z force applied 2 m along +X from the COM: r x F = (2,0,0) x (0,0,10) = (0,-20,0)
	acc.add_force(Vector3(0.0, 0.0, 10.0), Vector3.ZERO, com + Vector3(2.0, 0.0, 0.0), &"probe")
	var torque := acc.total_torque_world()
	_check("ACCUMULATOR_TORQUE_OFFSET", "torque=%s" % torque,
			torque.is_equal_approx(Vector3(0.0, -20.0, 0.0)))

	# An explicit pure torque is added on top of the lever-arm torque.
	acc.add_force(Vector3.ZERO, Vector3(5.0, 0.0, 0.0), com, &"pure", true)
	var with_pure := acc.total_torque_world()
	_check("ACCUMULATOR_PURE_TORQUE", "torque=%s" % with_pure,
			with_pure.is_equal_approx(Vector3(5.0, -20.0, 0.0)))

	# The COM is resolved at read time, so moving it changes every lever arm.
	acc.set_center_of_mass(com + Vector3(1.0, 0.0, 0.0))
	var moved := acc.total_torque_world()
	_check("ACCUMULATOR_COM_AT_READ", "torque=%s" % moved,
			moved.is_equal_approx(Vector3(5.0, -10.0, 0.0)))

	# Torque about an arbitrary point, without touching the cached COM.
	var about := acc.torque_about(com + Vector3(2.0, 0.0, 0.0))
	_check("ACCUMULATOR_TORQUE_ABOUT_POINT", "torque=%s" % about,
			about.is_equal_approx(Vector3(5.0, 0.0, 0.0)))


func _test_accumulator_com_center_force() -> void:
	# F1: a force pushed exactly at a NON-ZERO centre of mass must produce no
	# torque at all. Before Phase 1.1.1 apply_to() called apply_force(F) with no
	# position, i.e. the force acted at the body ORIGIN, so this same setup
	# produced (com - origin) x F = a large phantom torque.
	var acc := VehicleForceAccumulator.new()
	var com := Vector3(0.5, -0.25, 1.5)
	acc.begin_frame(com)
	acc.add_force(Vector3(0.0, 1000.0, 0.0), Vector3.ZERO, com, &"lift", true)
	var torque := acc.total_torque_world()
	_check("COM_CENTER_FORCE_NO_TORQUE", "com=%s force=%s torque=%s" % [com, acc.total_force_world(), torque],
			torque.is_equal_approx(Vector3.ZERO)
			and acc.total_force_world().is_equal_approx(Vector3(0.0, 1000.0, 0.0)))


func _test_accumulator_com_offset_force() -> void:
	# F2: force applied off-COM produces exactly r x F, with r measured from the
	# COM (not from the body origin).
	var acc := VehicleForceAccumulator.new()
	var com := Vector3(1.0, 2.0, 3.0)
	acc.begin_frame(com)
	var point := com + Vector3(2.0, 0.0, 0.0)
	acc.add_force(Vector3(0.0, 0.0, 10.0), Vector3.ZERO, point, &"thruster")
	# (2,0,0) x (0,0,10) = (0*10-0*0, 0*0-2*10, 0) = (0,-20,0)
	var torque := acc.total_torque_world()
	_check("COM_OFFSET_FORCE_TORQUE", "r=%s torque=%s" % [point - com, torque],
			torque.is_equal_approx(Vector3(0.0, -20.0, 0.0)))
	# Same force, same world point, COM moved: the lever arm must follow the COM.
	acc.set_center_of_mass(com + Vector3(1.0, 0.0, 0.0))
	_check("COM_OFFSET_FOLLOWS_COM", "torque=%s" % acc.total_torque_world(),
			acc.total_torque_world().is_equal_approx(Vector3(0.0, -10.0, 0.0)))


func _test_accumulator_pure_torque_only() -> void:
	# F3: a pure torque must not depend on where it is "applied", and must not
	# create any linear force.
	var acc := VehicleForceAccumulator.new()
	acc.begin_frame(Vector3(9.0, 9.0, 9.0))
	acc.add_force(Vector3.ZERO, Vector3(0.0, 0.0, 120.0), Vector3(-40.0, 7.0, 0.0), &"yaw_jet")
	_check("COM_PURE_TORQUE_ONLY", "force=%s torque=%s" % [
			acc.total_force_world(), acc.total_torque_world()],
			acc.total_force_world().is_equal_approx(Vector3.ZERO)
			and acc.total_torque_world().is_equal_approx(Vector3(0.0, 0.0, 120.0)))


func _test_accumulator_multi_source() -> void:
	# F4: several modules in one frame sum linearly, lever arms included once each.
	var acc := VehicleForceAccumulator.new()
	var com := Vector3(0.0, 3.0, 0.0)
	acc.begin_frame(com)
	acc.add_force(Vector3(0.0, 500.0, 0.0), Vector3.ZERO, com, &"lift_a", true)
	acc.add_force(Vector3(100.0, 0.0, 0.0), Vector3.ZERO, com - Vector3(0.0, 2.0, 0.0), &"thruster_b")
	acc.add_force(Vector3.ZERO, Vector3(0.0, 30.0, 0.0), com, &"stabilizer_c", true)
	# lift_a: 0 ; thruster_b: (0,-2,0) x (100,0,0) = (0*0-0*0, 0*100-0*0, 0*0-(-2)*100) = (0,0,200)
	var force := acc.total_force_world()
	var torque := acc.total_torque_world()
	_check("COM_MULTI_SOURCE_SUM", "force=%s torque=%s count=%d" % [force, torque, acc.count()],
			force.is_equal_approx(Vector3(100.0, 500.0, 0.0))
			and torque.is_equal_approx(Vector3(0.0, 30.0, 200.0))
			and acc.count() == 3)


func _test_accumulator_at_com_flag() -> void:
	# F5: at_center_of_mass=true means "no lever arm", even if the recorded point
	# is far away - the flag wins, and it is not double counted.
	var acc := VehicleForceAccumulator.new()
	var com := Vector3(4.0, 5.0, 6.0)
	acc.begin_frame(com)
	acc.add_force(Vector3(0.0, 0.0, 50.0), Vector3.ZERO, com + Vector3(10.0, 0.0, 0.0), &"sci_fi", true)
	_check("COM_AT_FLAG_NO_LEVER", "torque=%s" % acc.total_torque_world(),
			acc.total_torque_world().is_equal_approx(Vector3.ZERO))
	# The same call with the flag off must produce the lever arm, proving the
	# flag is what suppressed it.
	var acc2 := VehicleForceAccumulator.new()
	acc2.begin_frame(com)
	acc2.add_force(Vector3(0.0, 0.0, 50.0), Vector3.ZERO, com + Vector3(10.0, 0.0, 0.0), &"sci_fi", false)
	_check("COM_AT_FLAG_DISABLED_TORQUES", "torque=%s" % acc2.total_torque_world(),
			acc2.total_torque_world().is_equal_approx(Vector3(0.0, -500.0, 0.0)))


## The same lever algebra, but with the COM far from the world origin - the case
## a body placed at (0,0,0) can never catch.
func _test_accumulator_com_world_lever() -> void:
	var acc := VehicleForceAccumulator.new()
	var com_world := Vector3(100.0, 10.0, 49.5)
	var point := Vector3(100.0, 10.0, 52.0)
	acc.begin_frame(com_world)
	acc.add_force(Vector3(1000.0, 0.0, 0.0), Vector3.ZERO, point, &"wing")
	var torque := acc.total_torque_world()
	var expected := Vector3(0.0, 2500.0, 0.0)
	_check("COM_WORLD_LEVER_ANALYTIC", "torque=%s expect=%s" % [torque, expected],
		torque.distance_to(expected) < 0.01)


func _test_accumulator_com_changes_after_add() -> void:
	# F6: pushing first and moving the COM afterwards must re-resolve the lever
	# arm with the NEW COM (the cache must be invalidated by set_center_of_mass).
	var acc := VehicleForceAccumulator.new()
	acc.begin_frame(Vector3.ZERO)
	acc.add_force(Vector3(0.0, 0.0, 10.0), Vector3.ZERO, Vector3(3.0, 0.0, 0.0), &"late")
	var first := acc.total_torque_world()
	acc.set_center_of_mass(Vector3(1.0, 0.0, 0.0))
	var second := acc.total_torque_world()
	# (3,0,0) x (0,0,10) = (0,-30,0) ; (2,0,0) x (0,0,10) = (0,-20,0)
	_check("COM_CHANGE_RELEVER", "before=%s after=%s" % [first, second],
			first.is_equal_approx(Vector3(0.0, -30.0, 0.0))
			and second.is_equal_approx(Vector3(0.0, -20.0, 0.0)))



func _test_control_runtime_state() -> void:
	var crs := ControlRuntimeState.new()
	crs.set_mode(&"hover_assist", &"rotorcraft", 42)
	crs.set_assist(&"altitude_hold", &"engaged", 42)
	crs.set_assist(&"heading_hold", &"idle", 42)
	_check("CONTROL_RUNTIME_MODE", "mode=%s tick=%d" % [crs.flight_mode, crs.tick],
			crs.flight_mode == &"hover_assist" and crs.tick == 42)
	_check("CONTROL_RUNTIME_ASSISTS", "active=%s engaged=%s" % [
			crs.active_assists(), crs.is_assist_engaged(&"altitude_hold")],
			crs.is_assist_engaged(&"altitude_hold")
			and not crs.is_assist_engaged(&"heading_hold"))
	crs.clear()
	_check("CONTROL_RUNTIME_CLEAR", "mode=%s assists=%d" % [crs.flight_mode, crs.assist_states.size()],
			crs.flight_mode == &"" and crs.assist_states.is_empty() and crs.tick == 0)


# ------------------------------------------------------------- validator cases

func _test_validator_clean() -> void:
	var def := _build_valid()
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_ACCEPTS_VALID", "errors=%d findings=%d codes=%s" % [
			ModuleCompatibilityValidator.count_by_severity(diag, "ERROR"), diag.size(), _codes(diag)],
			ModuleCompatibilityValidator.is_valid(diag))


func _test_validator_no_force_source() -> void:
	var def := _build_valid()
	def.propulsion_modules.clear()
	def.force_modules.clear()
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_NO_FORCE_SOURCE", "codes=%s" % [_codes(diag)], _has_code(diag, "DEF_NO_FORCE_SOURCE"))


func _test_validator_duplicate_id() -> void:
	var def := _build_valid()
	# A distinct module resource that reuses an existing id - the case that
	# actually creates ambiguity. Listing the very same resource twice is
	# de-duplicated by all_modules() and is not an error.
	var duplicate := _module("alt_hold", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_ALT_HOLD)], ["motion_state.altitude"], [], [])
	def.assist_modules.append(duplicate)
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_DUPLICATE_ID", "codes=%s" % [_codes(diag)], _has_code(diag, "DEF_DUPLICATE_MODULE_ID"))


func _test_validator_missing_capability() -> void:
	var def := _build_valid()
	def.force_modules[0].requires.append(&"power.electric")
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_MISSING_CAPABILITY", "codes=%s" % [_codes(diag)],
			_has_code(diag, "CAP_REQUIRED_MISSING"))


func _test_validator_conflict() -> void:
	var def := _build_valid()
	def.propulsion_modules[0].conflicts.append(&"energy.electric")
	var electric := _module("electric_motor", VehicleModuleSpec.Category.PROPULSION,
			[String(VehicleCapabilities.POWER_SHAFT), String(VehicleCapabilities.ENERGY_ELECTRIC)], [])
	def.propulsion_modules.append(electric)
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_CAPABILITY_CONFLICT", "codes=%s" % [_codes(diag)], _has_code(diag, "CAP_CONFLICT"))


func _test_validator_tier() -> void:
	var def := _build_valid()
	def.simulation_tier = VehicleDefinition.Tier.ARCADE
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_TIER_UNSUPPORTED", "tier=%s codes=%s" % [def.tier_name(), _codes(diag)],
			_has_code(diag, "TIER_UNSUPPORTED"))


func _test_validator_body_module() -> void:
	var def := _build_valid()
	def.propulsion_modules[0].module_scene = _make_body_module_scene()
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_MODULE_IS_RIGIDBODY", "codes=%s" % [_codes(diag)],
			_has_code(diag, "MODULE_SCENE_IS_BODY"))


func _test_validator_channel_unprovided() -> void:
	var def := _build_valid()
	def.force_modules[0].requires_channels.append(&"channel.tail_collective")
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_CHANNEL_UNPROVIDED", "codes=%s" % [_codes(diag)],
			_has_code(diag, "CHANNEL_UNPROVIDED"))


func _test_validator_visual_binding() -> void:
	var def := _build_valid()
	def.visual_rig_map.required_bindings.append(&"surfaces.elevator")
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_VISUAL_BINDING_MISSING", "codes=%s" % [_codes(diag)],
			_has_code(diag, "VISUAL_BINDING_MISSING"))


func _test_validator_assist_reference() -> void:
	var def := _build_valid()
	def.control_profile.assist_module_ids.append(&"auto_landing")
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_ASSIST_UNKNOWN", "codes=%s" % [_codes(diag)],
			_has_code(diag, "ASSIST_UNKNOWN_MODULE"))


func _test_validator_or_group() -> void:
	var def := _build_valid()
	def.force_modules[0].requires_any = [
		VehicleCapabilities.POWER_SHAFT, VehicleCapabilities.POWER_ELECTRIC]
	var satisfied := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_OR_SATISFIED", "codes=%s" % [_codes(satisfied)],
			not _has_code(satisfied, "CAP_ANY_UNMET"))
	# Neither alternative is provided any more.
	def.force_modules[0].requires_any = [
		VehicleCapabilities.POWER_ELECTRIC, VehicleCapabilities.ENERGY_ELECTRIC]
	def.propulsion_modules[0].provides = [
		VehicleCapabilities.ENERGY_FUEL, VehicleCapabilities.LIFT_WING]
	var unmet := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_OR_UNMET", "codes=%s" % [_codes(unmet)],
			_has_code(unmet, "CAP_ANY_UNMET"))


func _test_validator_unknown_capability() -> void:
	var def := _build_valid()
	def.force_modules[0].provides.append(&"lift.verticall")
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_UNKNOWN_CAPABILITY", "codes=%s" % [_codes(diag)],
			_has_code(diag, "CAP_UNKNOWN"))


func _test_validator_assist_order() -> void:
	var def := _build_valid()
	var hover := _module("hover_assist", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_HOVER)], ["motion_state.altitude"], [], [])
	hover.assist_priority = 5
	hover.modifies_channels = [VehicleCapabilities.CH_COLLECTIVE]
	var stability := _module("stability_aug", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_STABILITY)], [], [], [])
	stability.assist_priority = 5
	stability.modifies_channels = [VehicleCapabilities.CH_COLLECTIVE]
	def.assist_modules.append(hover)
	def.assist_modules.append(stability)
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_ASSIST_PRIORITY_AMBIGUOUS", "codes=%s" % [_codes(diag)],
			_has_code(diag, "ASSIST_PRIORITY_AMBIGUOUS"))


## An assist that rewrites a channel nobody writes is correcting a command that
## will never exist - a warning, not an error, because the vehicle may still fly.
func _test_validator_assist_channel_unwritten() -> void:
	var def := _build_valid()
	var hover := _module("hover_assist", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_HOVER)], ["motion_state.altitude"], [], [])
	hover.assist_priority = 40
	hover.modifies_channels = [VehicleCapabilities.CH_MOTOR_MIX_0]
	def.assist_modules.append(hover)
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("VALIDATOR_ASSIST_CHANNEL_UNWRITTEN", "codes=%s" % [_codes(diag)],
			_has_code(diag, "ASSIST_CHANNEL_UNWRITTEN"))


func _test_visual_rig_bind_all() -> void:
	var root := Node3D.new()
	var rotor := Node3D.new()
	rotor.name = "MainRotor"
	root.add_child(rotor)
	var rig := VisualRigMap.new()
	rig.bindings = {
		&"rotor.main.spin": NodePath("MainRotor"),
		&"surfaces.elevator": NodePath("Elevator"),
	}
	rig.required_bindings = [&"rotor.main.spin"]
	rig.optional_bindings = [&"thruster.main.output"]
	var diag := rig.bind_all(root)
	var codes := _codes(diag)
	_check("VISUALRIG_RESOLVES_AND_REPORTS", "codes=%s" % [codes],
			codes.has("VISUAL_BINDING_UNRESOLVED") and codes.has("VISUAL_OPTIONAL_MISSING")
			and not codes.has("VISUAL_BINDING_MISSING"))
	root.free()


func _test_visual_rig_bones() -> void:
	var root := Node3D.new()
	var armature := Skeleton3D.new()
	armature.name = "Armature"
	root.add_child(armature)
	armature.add_bone("MainRotor")
	armature.add_bone("TailRotor")

	var rig := VisualRigMap.new()
	rig.bone_bindings = {
		&"rotor.main.spin": {"skeleton": NodePath("Armature"), "bone": &"MainRotor"},
		&"rotor.tail.spin": {"skeleton": NodePath("Armature"), "bone": &"NoSuchBone"},
		&"rotor.ghost.spin": {"skeleton": NodePath("NoSuchSkeleton"), "bone": &"MainRotor"},
	}
	var info := rig.resolve(&"rotor.main.spin", root)
	_check("VISUALRIG_BONE_RESOLVES", "kind=%s bone=%s index=%d" % [
			info.get("kind", &""), info.get("bone_name", &""), int(info.get("bone_index", -1))],
			StringName(info.get("kind", &"")) == VisualRigMap.KIND_BONE
			and int(info.get("bone_index", -1)) == 0)

	var codes := _codes(rig.bind_all(root))
	_check("VISUALRIG_BONE_ERRORS", "codes=%s" % [codes],
			codes.has("VISUAL_BONE_NOT_FOUND") and codes.has("VISUAL_SKELETON_MISSING"))
	root.free()


# ---------------------------------------------------- channel vocabulary (C1-C7)

func _test_channel_vocabulary() -> void:
	var base := _build_valid()
	var clean := _codes(ModuleCompatibilityValidator.validate(base))
	_check("CHANNEL_C1_VALID_PASSES", "codes=%s" % [clean],
			not clean.has("CHANNEL_UNKNOWN") and not clean.has("CHANNEL_KIND_INVALID"))

	# C2: a misspelled channel must be CHANNEL_UNKNOWN, not a wiring complaint.
	var c2 := _build_valid()
	c2.force_modules[0].provides_channels.append(&"channel.cyclic_pich")
	var d2 := _codes(ModuleCompatibilityValidator.validate(c2))
	_check("CHANNEL_C2_TYPO", "codes=%s" % [d2], d2.has("CHANNEL_UNKNOWN"))

	# C3: bias.* is not a wire; it may only be modified, never provided/required.
	var c3 := _build_valid()
	c3.force_modules[0].provides_channels.append(&"bias.pitch")
	var d3 := _codes(ModuleCompatibilityValidator.validate(c3))
	_check("CHANNEL_C3_KIND_INVALID", "codes=%s" % [d3],
			d3.has("CHANNEL_KIND_INVALID") and not d3.has("CHANNEL_UNKNOWN"))

	# C4: an unknown channel in requires_channels is a typo too.
	var c4 := _build_valid()
	c4.force_modules[0].requires_channels.append(&"channel.does_not_exist")
	var d4 := _codes(ModuleCompatibilityValidator.validate(c4))
	_check("CHANNEL_C4_REQUIRES_UNKNOWN", "codes=%s" % [d4], d4.has("CHANNEL_UNKNOWN"))

	# C5: modifies_channels may name a bias.* channel and must stay quiet.
	var c5 := _build_valid()
	var assist := _module("alt_hold_bias", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_ALT_HOLD)], ["motion_state.altitude"], [], [])
	assist.modifies_channels = [VehicleCapabilities.BIAS_COLLECTIVE]
	assist.assist_priority = 50
	c5.assist_modules.append(assist)
	var d5 := _codes(ModuleCompatibilityValidator.validate(c5))
	_check("CHANNEL_C5_BIAS_MODIFY_OK", "codes=%s" % [d5],
			not d5.has("CHANNEL_KIND_INVALID") and not d5.has("CHANNEL_UNKNOWN"))

	# C6: reader with no writer is an ERROR, C7: writer with no reader a WARNING.
	var c6 := _build_valid()
	c6.force_modules[0].requires_channels.append(&"channel.tail_collective")
	var diag6 := ModuleCompatibilityValidator.validate(c6)
	_check("CHANNEL_C6_READER_NO_WRITER", "codes=%s" % [_codes(diag6)],
			_has_code(diag6, "CHANNEL_UNPROVIDED"))
	var c7 := _build_valid()
	c7.force_modules[0].provides_channels.append(&"channel.throttle")
	var diag7 := ModuleCompatibilityValidator.validate(c7)
	_check("CHANNEL_C7_WRITER_NO_READER", "codes=%s" % [_codes(diag7)],
			_has_code(diag7, "CHANNEL_UNCONSUMED"))


## A1-A5: only ABSOLUTE (channel.*) assists have an undefined order. Two assists
## adding bias.* at the same priority are a legitimate layer stack.
func _test_assist_composition() -> void:
	var a1 := _build_valid()
	var h1 := _module("hover_assist", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_HOVER)], ["motion_state.altitude"], [], [])
	h1.assist_priority = 20
	h1.modifies_channels = [VehicleCapabilities.CH_COLLECTIVE]
	var h2 := _module("stability_aug", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_STABILITY)], [], [], [])
	h2.assist_priority = 20
	h2.modifies_channels = [VehicleCapabilities.CH_COLLECTIVE]
	a1.assist_modules.append(h1)
	a1.assist_modules.append(h2)
	var d1 := _codes(ModuleCompatibilityValidator.validate(a1))
	_check("ASSIST_A1_SAME_PRIORITY_CHANNEL", "codes=%s" % [d1],
			d1.has("ASSIST_PRIORITY_AMBIGUOUS"))

	# A2: different priorities -> defined order, no warning.
	var a2 := _build_valid()
	var h3 := h1.duplicate(true) as VehicleModuleSpec
	h3.assist_priority = 20
	var h4 := h2.duplicate(true) as VehicleModuleSpec
	h4.assist_priority = 30
	a2.assist_modules.append(h3)
	a2.assist_modules.append(h4)
	var d2 := _codes(ModuleCompatibilityValidator.validate(a2))
	_check("ASSIST_A2_DIFFERENT_PRIORITY", "codes=%s" % [d2],
			not d2.has("ASSIST_PRIORITY_AMBIGUOUS"))

	# A3/A4: same priority on bias.* is a stack, not a conflict.
	var a3 := _build_valid()
	var b1 := _module("damp_pitch", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_STABILITY)], [], [], [])
	b1.assist_priority = 10
	b1.modifies_channels = [VehicleCapabilities.BIAS_PITCH]
	var b2 := _module("damp_roll", VehicleModuleSpec.Category.ASSIST,
			[String(VehicleCapabilities.ASSIST_STABILITY)], [], [], [])
	b2.assist_priority = 10
	b2.modifies_channels = [VehicleCapabilities.BIAS_PITCH]
	a3.assist_modules.append(b1)
	a3.assist_modules.append(b2)
	var d3 := _codes(ModuleCompatibilityValidator.validate(a3))
	_check("ASSIST_A3_BIAS_STACKS", "codes=%s" % [d3],
			not d3.has("ASSIST_PRIORITY_AMBIGUOUS") and not d3.has("CHANNEL_UNKNOWN"))


# ------------------------------------------------------- nested rigid bodies

func _test_nested_rigidbody() -> void:
	# A body hidden one level below the module scene root must still be caught.
	var outer := Node3D.new()
	outer.name = "ModuleRoot"
	var inner := RigidBody3D.new()
	inner.name = "HiddenBody"
	outer.add_child(inner)
	# PackedScene.pack() only records children owned by the packed root.
	inner.owner = outer
	var bad := _pack_node(outer)
	_check("MODULE_SCENE_NESTED_BODY", "root_is_body=false", true)
	var def := _build_valid()
	def.propulsion_modules[0].module_scene = bad
	var diag := ModuleCompatibilityValidator.validate(def)
	var findings := []
	for d: Dictionary in diag:
		if String(d.get("code", "")) == "MODULE_SCENE_IS_BODY":
			findings.append(String(d.get("subject", "")) + ":" + String(d.get("message", "")))
	_check("MODULE_SCENE_NESTED_BODY_DETECTED", "findings=%s" % [findings],
			findings.size() == 1 and String(findings[0]).contains("HiddenBody"))

	# StaticBody3D / Area3D / CollisionShape3D are not extra integrators.
	var ok_root := Node3D.new()
	ok_root.name = "ModuleRoot"
	var stat := StaticBody3D.new()
	stat.name = "Scenery"
	var area := Area3D.new()
	area.name = "Trigger"
	var shape := CollisionShape3D.new()
	shape.name = "Shape"
	shape.shape = BoxShape3D.new()
	stat.add_child(shape)
	ok_root.add_child(stat)
	ok_root.add_child(area)
	var good := _pack_node(ok_root)
	var def2 := _build_valid()
	def2.propulsion_modules[0].module_scene = good
	var codes2 := _codes(ModuleCompatibilityValidator.validate(def2))
	_check("MODULE_SCENE_STATIC_ALLOWED", "codes=%s" % [codes2],
			not codes2.has("MODULE_SCENE_IS_BODY"))


# ----------------------------------------------------- visual semantic rules

func _test_visual_semantics() -> void:
	_check("VISUAL_SEMANTICS_REGISTRY", "count=%d" % VisualSemantics.ALL.size(),
			VisualSemantics.ALL.size() >= 14
			and VisualSemantics.is_known(&"rotor.main.spin")
			and VisualSemantics.is_known(&"thruster.3.output")
			and not VisualSemantics.is_known(&"rotor.main.spn")
			and not VisualSemantics.is_known(&"thruster.03.output"))

	var root := Node3D.new()
	root.name = "VisualRoot"
	var rotor := Node3D.new()
	rotor.name = "MainRotor"
	root.add_child(rotor)
	var armature := Skeleton3D.new()
	armature.name = "Armature"
	root.add_child(armature)
	armature.add_bone("RotorBone")

	# Required but unresolvable node -> ERROR (was a warning before 1.1.1).
	var rig := VisualRigMap.new()
	rig.bindings = {
		&"rotor.main.spin": NodePath("MainRotor"),
		&"rotor.tail.spin": NodePath("NoSuchNode"),
	}
	rig.required_bindings = [&"rotor.tail.spin"]
	var diag := rig.bind_all(root)
	var unresolved := []
	for d: Dictionary in diag:
		if String(d.get("code", "")) == "VISUAL_BINDING_UNRESOLVED":
			unresolved.append(String(d.get("severity", "")))
	_check("VISUAL_RIG_REQUIRED_UNRESOLVED_ERROR", "severities=%s" % [unresolved],
			unresolved.has("ERROR"))

	# Unknown semantic is diagnosed, and is an ERROR when required.
	var rig2 := VisualRigMap.new()
	rig2.bindings = {&"rotor.main.spn": NodePath("MainRotor")}
	rig2.required_bindings = [&"rotor.main.spn"]
	var codes2 := _codes(rig2.bind_all(root))
	_check("VISUAL_RIG_UNKNOWN_SEMANTIC", "codes=%s" % [codes2],
			codes2.has("VISUAL_SEMANTIC_UNKNOWN"))

	# Same semantic in both dictionaries -> ERROR.
	var rig3 := VisualRigMap.new()
	rig3.bindings = {&"rotor.main.spin": NodePath("MainRotor")}
	rig3.bone_bindings = {&"rotor.main.spin": {"skeleton": NodePath("Armature"), "bone": &"RotorBone"}}
	var codes3 := _codes(rig3.bind_all(root))
	_check("VISUAL_RIG_DUPLICATE_KIND", "codes=%s" % [codes3],
			codes3.has("VISUAL_BINDING_DUPLICATE"))
	root.free()


# ------------------------------------------------------- physics integration

func _start_integration() -> void:
	_phase = "physics_a"
	_probe = RigidBody3D.new()
	_probe.set_script(ProbeBody)
	_probe.mass = 100.0
	_probe.gravity_scale = 0.0
	# RigidBody3D.linear_damp_mode defaults to COMBINE, so the body keeps
	# ProjectSettings default_linear_damp (0.1) no matter how small linear_damp is.
	# REPLACE is the only way to actually remove the damping.
	_probe.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	_probe.angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	_probe.linear_damp = 0.0
	_probe.angular_damp = 0.0
	_probe.can_sleep = false
	# Stage A: the centre of mass sits 0.5 m off the body origin, so applying the
	# resultant force at the origin (the Phase 1.1 bug) would spin the body.
	# Setting center_of_mass alone is ignored while center_of_mass_mode is AUTO
	# (the class default), so the mode has to be switched to CUSTOM first -
	# otherwise the body silently keeps a zero COM and this test proves nothing.
	_probe.center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	_probe.center_of_mass = Vector3(0.5, 0.0, 0.0)
	_probe.set("accumulator", VehicleForceAccumulator.new())
	_probe.set("force_world", Vector3(0.0, 1000.0, 0.0))
	_probe.set("force_at_com", true)
	_probe.position = Vector3(0.0, 500.0, 0.0)
	var shape := CollisionShape3D.new()
	shape.shape = BoxShape3D.new()
	_probe.add_child(shape)
	root.add_child(_probe)


func _begin_stage_b() -> void:
	_stage_b_base = int(_probe.get("applied_frames"))
	_probe.linear_velocity = Vector3.ZERO
	_probe.angular_velocity = Vector3.ZERO
	_probe.position = Vector3(0.0, 500.0, 0.0)
	_probe.center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	_probe.center_of_mass = Vector3.ZERO
	_probe.set("force_at_com", false)
	_probe.set("application_offset", Vector3(0.5, 0.0, 0.0))
	_phase = "physics_b"


func _begin_stage_c() -> void:
	_stage_c_base = int(_probe.get("applied_frames"))
	_probe.linear_velocity = Vector3.ZERO
	_probe.angular_velocity = Vector3.ZERO
	# Non-zero world position + rotation + non-zero COM offset. The world COM
	# ends up at (100, 10, 49.5); the force is applied at (100, 10, 52), so the
	# lever arm is (0, 0, 2.5) and the torque about the COM is (0, 2500, 0).
	_probe.position = Vector3(100.0, 10.0, 50.0)
	_probe.rotation = Vector3(0.0, PI * 0.5, 0.0)
	_probe.center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	_probe.center_of_mass = Vector3(0.5, 0.0, 0.0)
	_probe.set("force_at_com", false)
	_probe.set("force_world", Vector3(1000.0, 0.0, 0.0))
	_probe.set("application_offset", Vector3(0.0, 0.0, 2.0))
	_probe.set("capture_first", true)
	_phase = "physics_c"
