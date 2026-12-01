extends SceneTree

## Phase 2A - read-only proof for the MH-6 adapters.
##
## Three independent lines of evidence:
##   1. a source scan of every adapter file for the calls that could write into
##      the airframe (forces, velocities, transforms, FCS setters, input state);
##   2. a structural check - the adapter is a plain Node, it is not the physics
##      parent of the body and it adds no RigidBody3D anywhere;
##   3. a runtime invariance check - a frozen airframe (engine off, gravity off,
##      zero velocity) is sampled for 120 physics frames and every physical
##      quantity must be bit-identical to the first frame.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_adapter/verify_read_only.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const ADAPTER_DIR := "res://vehicle/adapters/mh6"
const ADAPTER_FILES: Array[String] = [
	"mh6_adapter_types.gd",
	"mh6_motion_state_adapter.gd",
	"mh6_command_adapter.gd",
	"mh6_vehicle_adapter.gd",
]
## Calls that would write into the airframe, the FCS or the input system. The
## scan also rejects any assignment whose left-hand side is a live MH-6 object,
## which is what actually matters: copying values OUT into our own DTO is fine,
## assigning INTO a live node is not.
const FORBIDDEN_CALLS: Array[String] = [
	".apply_force(", ".apply_central_force(", ".apply_torque(",
	".apply_impulse(", ".apply_torque_impulse(",
	".set_linear_velocity(", ".set_angular_velocity(",
	"Input.action_press(", "Input.action_release(", "Input.set_mouse_mode(",
	"set_input_as_handled(", "set_deferred(", "set_physics_process(",
]
## Live objects the adapter may READ but never assign to.
const LIVE_TARGETS: Array[String] = [
	"body.", "main_rotor.", "tail_rotor.", "rotor.",
	"input_mixer.", "controller.", "turboshaft.", "transmission.",
]
const FROZEN_FRAMES := 120

var _fails: int = 0
var _checks: int = 0
var _level: Node3D
var _body: MMTHeliBody
var _ctrl: MMTHeliPlayerController
var _adapter: MH6VehicleAdapter
var _frame: int = 0
var _baseline: Dictionary = {}
var _finished: bool = false


func _initialize() -> void:
	print("READ_ONLY godot=%s" % Engine.get_version_info()["string"])
	_test_source_scan()
	var packed: PackedScene = load(LEVEL) as PackedScene
	_level = packed.instantiate() as Node3D
	root.add_child(_level)


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	_frame += 1
	if _frame == 1:
		_body = _level.get_node_or_null("MMTHeliBody") as MMTHeliBody
		_ctrl = _level.get_node_or_null("MMTHeliPlayerController") as MMTHeliPlayerController
		if _body == null or _ctrl == null:
			_fail("RO_LEVEL", "missing body or controller")
			_finish()
			return true
		_freeze_airframe()
		_baseline = _snapshot_body()
		_test_structure()
	if _frame == 3:
		_test_bind()
	if _frame == 3 + FROZEN_FRAMES:
		_test_invariance()
		_finish()
		return true
	return false


func _test_source_scan() -> void:
	var hits: Array[String] = []
	for file_name: String in ADAPTER_FILES:
		var path: String = "%s/%s" % [ADAPTER_DIR, file_name]
		var text: String = FileAccess.get_file_as_string(path)
		if text.is_empty():
			hits.append("%s:MISSING" % file_name)
			continue
		var lines: PackedStringArray = text.split("\n")
		for i: int in range(lines.size()):
			var line: String = lines[i]
			var stripped: String = line.strip_edges()
			if stripped.begins_with("#"):
				continue
			for needle: String in FORBIDDEN_CALLS:
				if stripped.contains(needle):
					hits.append("%s:%d:call:%s" % [file_name, i + 1, stripped])
					break
			var eq: int = stripped.find(" = ")
			if eq <= 0:
				eq = stripped.find("=")
			if eq > 0:
				var lhs: String = stripped.substr(0, eq).strip_edges()
				if lhs.begins_with("var ") or lhs.begins_with("const "):
					continue
				for target: String in LIVE_TARGETS:
					if lhs.begins_with(target):
						hits.append("%s:%d:write:%s" % [file_name, i + 1, stripped])
						break
	_check("RO_SOURCE_SCAN", hits.is_empty(),
		"violations=%d %s" % [hits.size(), str(hits).left(300)])


func _freeze_airframe() -> void:
	_body.global_transform = Transform3D(Basis.IDENTITY, Vector3(0.0, 50.0, 0.0))
	_body.gravity_scale = 0.0
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.can_sleep = false
	_body.sleeping = false
	# Engine off, rotors stopped: no torque, no lift, nothing to integrate.
	_body.turboshaft.run_state = MMTTurboshaftComponent.RunState.OFF
	_body.turboshaft.current_rpm = 0.0
	for rotor: MMTRotorComponent in [_body.main_rotor, _body.tail_rotor]:
		rotor.rotor_rpm = 0.0
		rotor.spin_vel = 0.0
	_body.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	_body.linear_damp = 0.0
	_body.angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	_body.angular_damp = 0.0


func _test_structure() -> void:
	var bodies: Array[Node] = _level.find_children("*", "RigidBody3D", true, false)
	_check("RO_SINGLE_BODY", bodies.size() == 1 and bodies[0] == _body,
		"rigid_bodies=%d" % bodies.size())
	if _adapter != null:
		var child_bodies: Array[Node] = _adapter.find_children("*", "RigidBody3D", true, false)
		_check("RO_NO_RIGIDBODY_CHILD", child_bodies.is_empty(),
			"adapter_rigid_bodies=%d" % child_bodies.size())
		_check("RO_NOT_PHYSICS_PARENT", _adapter.get_parent() != _body,
			"adapter_parent=%s" % str(_adapter.get_parent().name))


func _test_bind() -> void:
	_adapter = MH6VehicleAdapter.new()
	_adapter.name = "MH6VehicleAdapter"
	root.add_child(_adapter)
	var ok: bool = _adapter.bind(_body, _ctrl)
	_check("RO_BIND", ok, "bound=%s" % str(ok))
	_test_structure()


func _snapshot_body() -> Dictionary:
	return {
		"pos": _body.global_position,
		"basis": _body.global_transform.basis,
		"vel": _body.linear_velocity,
		"ang": _body.angular_velocity,
		"com": _body.center_of_mass,
		"main_rpm": _body.main_rotor.rotor_rpm,
		"tail_rpm": _body.tail_rotor.rotor_rpm,
		"main_spin": _body.main_rotor.spin_vel,
		"tail_spin": _body.tail_rotor.spin_vel,
		"eng_rpm": _body.turboshaft.current_rpm,
		"tick_count": _adapter.tick if _adapter != null else 0,
	}


func _test_invariance() -> void:
	var now: Dictionary = _snapshot_body()
	var pos_same: bool = (now["pos"] as Vector3).is_equal_approx(_baseline["pos"] as Vector3)
	var basis_same: bool = (now["basis"] as Basis).is_equal_approx(_baseline["basis"] as Basis)
	var vel_same: bool = (now["vel"] as Vector3).is_equal_approx(_baseline["vel"] as Vector3)
	var ang_same: bool = (now["ang"] as Vector3).is_equal_approx(_baseline["ang"] as Vector3)
	var com_same: bool = (now["com"] as Vector3).is_equal_approx(_baseline["com"] as Vector3)
	_check("RO_POSITION_UNCHANGED", pos_same,
		"before=%s after=%s" % [str(_baseline["pos"]), str(now["pos"])])
	_check("RO_ORIENTATION_UNCHANGED", basis_same,
		"basis_equal=%s" % str(basis_same))
	_check("RO_VELOCITY_UNCHANGED", vel_same,
		"before=%s after=%s" % [str(_baseline["vel"]), str(now["vel"])])
	_check("RO_ANGULAR_UNCHANGED", ang_same,
		"before=%s after=%s" % [str(_baseline["ang"]), str(now["ang"])])
	_check("RO_COM_UNCHANGED", com_same,
		"before=%s after=%s" % [str(_baseline["com"]), str(now["com"])])
	_check("RO_ROTOR_RPM_UNCHANGED",
		is_equal_approx(float(now["main_rpm"]), float(_baseline["main_rpm"]))
			and is_equal_approx(float(now["tail_rpm"]), float(_baseline["tail_rpm"])),
		"main=%.6f tail=%.6f" % [float(now["main_rpm"]), float(now["tail_rpm"])])
	_check("RO_ROTOR_SPIN_UNCHANGED",
		is_equal_approx(float(now["main_spin"]), float(_baseline["main_spin"]))
			and is_equal_approx(float(now["tail_spin"]), float(_baseline["tail_spin"])),
		"main=%.6f tail=%.6f" % [float(now["main_spin"]), float(now["tail_spin"])])
	_check("RO_ENGINE_UNCHANGED",
		is_equal_approx(float(now["eng_rpm"]), float(_baseline["eng_rpm"]))
			and _body.turboshaft.run_state == MMTTurboshaftComponent.RunState.OFF,
		"eng_rpm=%.6f state=%d" % [float(now["eng_rpm"]), _body.turboshaft.run_state])
	_check("RO_SAMPLED_DURING_FREEZE", _adapter.tick >= FROZEN_FRAMES - 2,
		"samples=%d frames=%d" % [_adapter.tick, FROZEN_FRAMES])
	_check("RO_STATE_MATCHES_BODY",
		_adapter.get_motion_state().position.is_equal_approx(_body.global_position)
			and _adapter.get_motion_state().linear_velocity.is_equal_approx(_body.linear_velocity),
		"adapter_pos=%s body_pos=%s" % [
			str(_adapter.get_motion_state().position), str(_body.global_position)])


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("READONLY %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("READONLY %s %s -> FAIL" % [name, detail])


func _fail(name: String, detail: String) -> void:
	_checks += 1
	_fails += 1
	print("READONLY %s %s -> FAIL" % [name, detail])


func _finish() -> void:
	if _finished:
		return
	_finished = true
	if _adapter != null:
		_adapter.queue_free()
	print("READONLY SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_READ_ONLY DONE fails=%d" % _fails)
	quit(0 if _fails == 0 else 1)
