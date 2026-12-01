extends SceneTree

## Phase 2B-02 - audit the ENGINE-managed contributions (E1..E6).
##
## The framework must never turn gravity, contact, or the engine's own damping
## into a ForceContribution: they are applied by the physics server, not by any
## line of MH-6 code. This test reads the runtime values the engine will use,
## so the audit can cite measurements instead of assumptions.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_force_shadow/verify_engine_forces.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"

var _checks: int = 0
var _fails: int = 0
var _finished: bool = false
var _frame: int = 0
var _body: MMTHeliBody


func _initialize() -> void:
	print("ENGINE_AUDIT godot=%s" % Engine.get_version_info()["string"])
	print("ENGINE_AUDIT project_default_linear_damp=%s project_default_angular_damp=%s" % [
		str(ProjectSettings.get_setting("physics/3d/default_linear_damp", 0.1)),
		str(ProjectSettings.get_setting("physics/3d/default_angular_damp", 0.1))])


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if not condition:
		_fails += 1
	print("ENGINE %s %s -> %s" % [name, detail, "PASS" if condition else "FAIL"])


func _physics_process(_delta: float) -> bool:
	if _finished:
		return true
	_frame += 1
	if _frame == 1:
		var packed: PackedScene = load(LEVEL) as PackedScene
		var level: Node3D = packed.instantiate() as Node3D
		root.add_child(level)
		_body = level.get_node("MMTHeliBody") as MMTHeliBody
		_audit()
		level.free()
		_finished = true
		print("ENGINE SUMMARY checks=%d fails=%d" % [_checks, _fails])
		quit(0 if _fails == 0 else 1)
	return false


func _audit() -> void:
	# E1 gravity: applied by the physics server from gravity_scale * gravity.
	_check("E1_GRAVITY_SCALE", absf(_body.gravity_scale - 1.0) < 1e-9,
			"gravity_scale=%.6f mass=%.3f (gravity is applied by the engine, never by the recorder)" % [
				_body.gravity_scale, _body.mass])
	# E3/E4 damping: _ready() replaces both modes and zeroes the values.
	_check("E3_LINEAR_DAMP_MODE",
			_body.linear_damp_mode == RigidBody3D.DAMP_MODE_REPLACE,
			"linear_damp_mode=%d (0=COMBINE 1=REPLACE) linear_damp=%.6f" % [
				_body.linear_damp_mode, _body.linear_damp])
	_check("E3_LINEAR_DAMP_ZERO", absf(_body.linear_damp) < 1e-9,
			"linear_damp=%.6f (REPLACE with 0 disables the project default)" % _body.linear_damp)
	_check("E4_ANGULAR_DAMP_MODE",
			_body.angular_damp_mode == RigidBody3D.DAMP_MODE_REPLACE,
			"angular_damp_mode=%d (0=COMBINE 1=REPLACE) angular_damp=%.6f" % [
				_body.angular_damp_mode, _body.angular_damp])
	_check("E4_ANGULAR_DAMP_ZERO", absf(_body.angular_damp) < 1e-9,
			"angular_damp=%.6f" % _body.angular_damp)
	# E5/E6 constant force / torque: must be zero, otherwise an invisible extra
	# contribution exists that nothing in the audit can see.
	_check("E5_CONSTANT_FORCE_ZERO", _body.constant_force.length() < 1e-9,
			"constant_force=%s" % str(_body.constant_force))
	_check("E6_CONSTANT_TORQUE_ZERO", _body.constant_torque.length() < 1e-9,
			"constant_torque=%s" % str(_body.constant_torque))
	# E2 contact: no MH-6 code observes or injects contact; the solver does.
	_check("E2_CONTACT_NOT_IN_CODE", not _body.has_method("get_ground_contact_state"),
			"body has no contact-state API (ground_contact stays UNKNOWN in the adapter)")
