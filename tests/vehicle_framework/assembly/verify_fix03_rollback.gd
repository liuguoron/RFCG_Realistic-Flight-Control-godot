extends SceneTree

## Phase 2D closeout FIX-03 — a failed assembly must leave no trace.
##
## Before the fix `_fail_attempt()` freed the module nodes but left the body with
## whatever the PhysicalProfile had already written (mass, damping, gravity,
## collision layers) and kept the collision shapes it had created. A retry then
## started from a body that no longer matched the scene.
##
## Two scenarios, because they prove different halves of the contract:
##   A — body WITHOUT authored collision: the shapes the assembly created must be
##       removed again, otherwise a retry would double the collider.
##   B — body WITH authored collision: the scene's own collider must survive.

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _done: bool = false


func _physics_process(_delta: float) -> bool:
	_frame += 1
	if _frame < 2 or _done:
		return _done
	_done = true
	_run_scenario_a()
	_run_scenario_b()
	print("FIX03_SUMMARY checks=%d fails=%d -> %s" % [_checks, _fails,
		"PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
	return true


## Failure after profiles + collision were applied, on a body that had none.
func _run_scenario_a() -> void:
	var node := _authored_body(1200.0, false)
	var asm := VehicleAssembly.new()
	asm.configure(_definition(true), node, null, null)
	var ready := asm.build()

	_check("F03_FAILED_BUILD_REJECTED", not ready, "state=%s" % asm.state_name())
	_check("F03_STATE_IS_FAILED", asm.state_name() == "FAILED", asm.state_name())
	# Every one of the 11 snapshot properties, not just the four that happen to be
	# convenient. The modes matter: the profile switches COM/damping to CUSTOM and
	# REPLACE, so restoring only the numeric value would leave the body in a
	# different integration mode than the scene authored.
	_check_restored("F03_ROLLBACK", node, 1200.0)
	_check("F03_OWNED_COLLISION_REMOVED", _count_shapes(node) == 0,
			"shapes under body=%d (expected 0: all created by this assembly)" % _count_shapes(node))
	_check("F03_NO_MODULE_INSTANCES_LEFT", asm.module_count() == 0,
			"modules=%d" % asm.module_count())
	_check("F03_NO_ACTIVE_MODULES", asm.active_modules().size() == 0,
			"active=%d" % asm.active_modules().size())
	_check("F03_NO_MODULE_NODES_UNDER_BODY", _count_module_nodes(node) == 0,
			"module nodes left=%d" % _count_module_nodes(node))

	# Same body, same assembly object: a second attempt must be able to succeed.
	var asm2 := VehicleAssembly.new()
	asm2.configure(_definition(false), node, null, null)
	var ready2 := asm2.build()
	_check("F03_REBUILD_AFTER_FAILURE_READY", ready2,
			"state=%s codes=%s" % [asm2.state_name(), str(asm2.error_codes())])
	_check("F03_REBUILD_APPLIES_PROFILE", is_equal_approx(node.mass, 800.0),
			"mass=%s" % str(node.mass))
	_check("F03_REBUILD_CREATES_COLLISION", _count_shapes(node) == 1,
			"shapes under body=%d (exactly the one profile shape)" % _count_shapes(node))

	asm2.teardown()
	_check("F03_TEARDOWN_RESTORES_MASS", is_equal_approx(node.mass, 1200.0),
			"mass=%s" % str(node.mass))
	# Teardown makes the same promise as rollback: the body goes back to the scene.
	_check_restored("F03_TEARDOWN", node, 1200.0)
	_check("F03_TEARDOWN_REMOVES_OWNED_COLLISION", _count_shapes(node) == 0,
			"shapes under body=%d" % _count_shapes(node))
	node.free()


## Failure on a body whose collision belongs to the scene.
func _run_scenario_b() -> void:
	var node := _authored_body(1000.0, true)
	var authored := node.get_node("AuthoredShape") as CollisionShape3D
	var asm := VehicleAssembly.new()
	asm.configure(_definition(true), node, null, null)
	var ready := asm.build()
	_check("F03_FAILED_BUILD_REJECTED_WITH_AUTHORED_COLLISION", not ready,
			"state=%s" % asm.state_name())
	_check("F03_AUTHORED_COLLISION_SURVIVES", is_instance_valid(authored)
			and authored.get_parent() == node,
			"authored parent=%s" % (authored.get_parent().name if is_instance_valid(authored) else "freed"))
	_check("F03_AUTHORED_COLLISION_NOT_DUPLICATED", _count_shapes(node) == 1,
			"shapes under body=%d" % _count_shapes(node))
	_check("F03_AUTHORED_COLLISION_IS_OURS", authored.shape != null,
			"shape=%s" % (authored.shape.get_class() if authored.shape != null else "<null>"))
	node.free()


# ------------------------------------------------------------------ helpers

func _authored_body(mass: float, with_collision: bool) -> RigidBody3D:
	var node := AssemblyCloseoutFixture.body(self, mass)
	# Deliberately the OPPOSITE modes from what the profile writes, so a restore
	# that only copies numbers back (and forgets the mode) fails the assertion.
	node.center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_AUTO
	node.center_of_mass = Vector3.ZERO
	node.inertia = Vector3.ZERO
	node.linear_damp_mode = RigidBody3D.DAMP_MODE_COMBINE
	node.linear_damp = 0.75
	node.angular_damp_mode = RigidBody3D.DAMP_MODE_COMBINE
	node.angular_damp = 0.25
	node.gravity_scale = 1.0
	node.collision_layer = 5
	node.collision_mask = 6
	if with_collision:
		var authored := CollisionShape3D.new()
		authored.name = "AuthoredShape"
		authored.shape = BoxShape3D.new()
		node.add_child(authored)
	return node


## Asserts all 11 properties the assembly snapshots. Used after rollback AND after
## teardown, because both promise the same restoration.
func _check_restored(prefix: String, node: RigidBody3D, mass: float) -> void:
	_check("%s_MASS" % prefix, is_equal_approx(node.mass, mass),
			"mass=%s expected=%s" % [str(node.mass), str(mass)])
	_check("%s_COM_MODE" % prefix, node.center_of_mass_mode == RigidBody3D.CENTER_OF_MASS_MODE_AUTO,
			"com_mode=%d expected=%d" % [node.center_of_mass_mode, RigidBody3D.CENTER_OF_MASS_MODE_AUTO])
	_check("%s_COM" % prefix, node.center_of_mass.is_equal_approx(Vector3.ZERO),
			"com=%s expected=(0, 0, 0)" % str(node.center_of_mass))
	_check("%s_INERTIA" % prefix, node.inertia.is_equal_approx(Vector3.ZERO),
			"inertia=%s expected=(0, 0, 0)" % str(node.inertia))
	_check("%s_LINEAR_DAMP_MODE" % prefix,
			node.linear_damp_mode == RigidBody3D.DAMP_MODE_COMBINE,
			"linear_damp_mode=%d expected=%d" % [node.linear_damp_mode, RigidBody3D.DAMP_MODE_COMBINE])
	_check("%s_LINEAR_DAMP" % prefix, is_equal_approx(node.linear_damp, 0.75),
			"linear_damp=%s expected=0.75" % str(node.linear_damp))
	_check("%s_ANGULAR_DAMP_MODE" % prefix,
			node.angular_damp_mode == RigidBody3D.DAMP_MODE_COMBINE,
			"angular_damp_mode=%d expected=%d" % [node.angular_damp_mode, RigidBody3D.DAMP_MODE_COMBINE])
	_check("%s_ANGULAR_DAMP" % prefix, is_equal_approx(node.angular_damp, 0.25),
			"angular_damp=%s expected=0.25" % str(node.angular_damp))
	_check("%s_GRAVITY" % prefix, is_equal_approx(node.gravity_scale, 1.0),
			"gravity_scale=%s expected=1.0" % str(node.gravity_scale))
	_check("%s_COLLISION_LAYER" % prefix, node.collision_layer == 5,
			"layer=%d expected=5" % node.collision_layer)
	_check("%s_COLLISION_MASK" % prefix, node.collision_mask == 6,
			"mask=%d expected=6" % node.collision_mask)


func _count_shapes(node: Node) -> int:
	var count := 0
	for child: Node in node.get_children():
		if child is CollisionShape3D:
			count += 1
	return count


func _count_module_nodes(node: Node) -> int:
	var count := 0
	for child: Node in node.get_children():
		if not (child is CollisionShape3D) and child.get_script() != null:
			count += 1
	return count


func _definition(with_failing_module: bool) -> VehicleDefinition:
	var control_slot := AssemblyCloseoutFixture.slot("ctl", "control",
			[VehicleCapabilities.CONTROL_YAW], [], [VehicleCapabilities.CH_YAW_TORQUE])
	var def := AssemblyCloseoutFixture.definition([control_slot])
	if with_failing_module:
		# A module that instantiates, binds and initialises — then refuses. The
		# refusal must come after the profile/collision steps to test the rollback.
		var broken := AssemblyCloseoutFixture.slot("broken", "thrust",
				[VehicleCapabilities.THRUST_FORWARD], [], [])
		broken.spec.module_scene = load(AssemblyCloseoutFixture.FAILING_SCENE) as PackedScene
		var typed: Array[VehicleModuleInstanceSpec] = def.module_instances
		typed.append(broken)
		def.module_instances = typed
	var profile := PhysicalProfile.new()
	profile.mass = 800.0
	# Non-zero on purpose: a zero offset/inertia means "keep the body's value", so
	# leaving them at zero would make the COM/inertia branches untested.
	profile.center_of_mass_offset = Vector3(-0.4, 0.5, 0.1)
	profile.inertia = Vector3(900.0, 1000.0, 1100.0)
	profile.linear_damp = 2.5
	profile.angular_damp = 1.5
	profile.gravity_scale = 0.5
	profile.collision_layer = 7
	profile.collision_mask = 8
	profile.apply_collision_layers = true
	def.physical_profile = profile
	return def


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if condition:
		print("CHECK %s PASS %s" % [name, detail])
	else:
		_fails += 1
		print("CHECK %s FAIL %s" % [name, detail])
