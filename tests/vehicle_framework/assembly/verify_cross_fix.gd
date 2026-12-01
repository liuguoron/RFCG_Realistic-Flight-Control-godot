extends SceneTree

## Phase 2D closeout §5 — cross-fix combinations.
##
## Each fix passes on its own; these cases check that they still hold when they
## meet. The interesting ones are the ordering questions: does a definition-level
## rejection still avoid touching the body, and does a failure that happens AFTER
## the proxy was added clean it up again?

var _checks: int = 0
var _fails: int = 0
var _frame: int = 0
var _done: bool = false


func _physics_process(_delta: float) -> bool:
	_frame += 1
	if _frame < 2 or _done:
		return _done
	_done = true
	_run_all()
	print("CROSS_SUMMARY checks=%d fails=%d -> %s" % [_checks, _fails,
		"PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
	return true


func _run_all() -> void:
	_disabled_provider_with_proxy()
	_invalid_profile_with_proxy()
	_proxy_rolls_back_after_module_failure()
	_optional_disabled_with_proxy()
	_bad_proxy_with_disabled_module()
	_failure_keeps_authored_collision()
	_rebuild_with_proxy_does_not_double()
	_all_control_disabled_with_proxy()
	# §5 scenarios that the cases above do not cover on their own.
	_required_module_disabled_with_valid_profile()
	_teardown_then_rebuild()
	_repeated_failures_then_success()


## 1. Dependency failure with a proxy declared: the proxy is applied before the
## dependency check, so the rollback has to remove it again.
func _disabled_provider_with_proxy() -> void:
	var control := AssemblyCloseoutFixture.slot("ctl", "control",
			[VehicleCapabilities.CONTROL_YAW], [], [VehicleCapabilities.CH_YAW_TORQUE])
	var engine := AssemblyCloseoutFixture.slot("eng", "propulsion",
			[VehicleCapabilities.POWER_SHAFT], [], [], false)
	var driver := AssemblyCloseoutFixture.slot("drv", "thrust",
			[VehicleCapabilities.THRUST_FORWARD], [VehicleCapabilities.POWER_SHAFT], [])
	var def := _definition_with([control, engine, driver], 2)
	var node := AssemblyCloseoutFixture.body(self, 900.0)
	var asm := _build(def, node)
	_check("X1_DEPENDENCY_STILL_ENFORCED", not asm.is_ready()
			and asm.error_codes().has("ASSEMBLY_DEPENDENCY_DISABLED"),
			"codes=%s" % str(asm.error_codes()))
	_check("X1_PROXY_CLEANED_AFTER_DEPENDENCY_FAILURE", _count_shapes(node) == 0
			and node.get_node_or_null("AssemblyCollisionProxy") == null,
			"shapes=%d children=%d" % [_count_shapes(node), node.get_child_count()])
	asm.teardown()
	node.free()


## 2. A definition-level rejection must not reach the body at all.
func _invalid_profile_with_proxy() -> void:
	var control := AssemblyCloseoutFixture.slot("ctl", "control",
			[VehicleCapabilities.CONTROL_YAW], [], [VehicleCapabilities.CH_YAW_TORQUE])
	var def := _definition_with([control], 3)
	def.physical_profile.mass = -1.0
	var node := AssemblyCloseoutFixture.body(self, 777.0)
	var asm := _build(def, node)
	_check("X2_INVALID_PROFILE_STILL_REJECTED", not asm.is_ready()
			and asm.error_codes().has("PHYS_MASS_NEGATIVE"),
			"codes=%s" % str(asm.error_codes()))
	_check("X2_PROXY_NEVER_CREATED", _count_shapes(node) == 0
			and node.get_node_or_null("AssemblyCollisionProxy") == null,
			"shapes=%d" % _count_shapes(node))
	_check("X2_BODY_UNTOUCHED", is_equal_approx(node.mass, 777.0),
			"mass=%s" % str(node.mass))
	asm.teardown()
	node.free()


## 3. Failure after the proxy was instantiated, then a successful retry.
func _proxy_rolls_back_after_module_failure() -> void:
	var def := _definition_with([_control_slot(), _broken_slot()], 3)
	var node := AssemblyCloseoutFixture.body(self, 640.0)
	var asm := _build(def, node)
	_check("X3_FAILURE_AFTER_PROXY_REJECTED", not asm.is_ready(), "state=%s" % asm.state_name())
	_check("X3_PROXY_REMOVED_ON_FAILURE", node.get_node_or_null("AssemblyCollisionProxy") == null,
			"children=%d" % node.get_child_count())
	var retry := _build(_definition_with([_control_slot()], 3), node)
	_check("X3_RETRY_READY_WITH_PROXY", retry.is_ready()
			and _count_shapes(node) == 3,
			"state=%s shapes=%d" % [retry.state_name(), _count_shapes(node)])
	retry.teardown()
	node.free()


## 4. A disabled optional module and a proxy are independent concerns.
func _optional_disabled_with_proxy() -> void:
	var assist := AssemblyCloseoutFixture.slot("assist", "assist",
			[VehicleCapabilities.ASSIST_STABILITY], [], [], false)
	var def := _definition_with([_control_slot(), assist], 1)
	var node := AssemblyCloseoutFixture.body(self, 500.0)
	var asm := _build(def, node)
	_check("X4_OPTIONAL_DISABLED_WITH_PROXY_READY", asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(asm.error_codes())])
	_check("X4_PROXY_APPLIED", _count_shapes(node) == 1, "shapes=%d" % _count_shapes(node))
	_check("X4_DISABLED_NOT_ACTIVE", asm.instance_of(&"assist") != null
			and asm.instance_of(&"assist").state == VehicleModuleInstance.State.DISABLED,
			"state=%s" % (asm.instance_of(&"assist").state_name() if asm.instance_of(&"assist") else "missing"))
	asm.teardown()
	node.free()


## 5. Two independent defects report the one that stops assembly first.
func _bad_proxy_with_disabled_module() -> void:
	var assist := AssemblyCloseoutFixture.slot("assist", "assist",
			[VehicleCapabilities.ASSIST_STABILITY], [], [], false)
	var def := _definition_with([_control_slot(), assist], 0)
	def.collision_profile.proxy_scene = AssemblyCloseoutFixture.proxy_scene(0, false)
	var node := AssemblyCloseoutFixture.body(self, 500.0)
	var asm := _build(def, node)
	_check("X5_BAD_PROXY_REPORTED", not asm.is_ready()
			and asm.error_codes().has("ASSEMBLY_PROXY_NO_COLLISION"),
			"codes=%s" % str(asm.error_codes()))
	asm.teardown()
	node.free()


## 6. Authored collision survives a failure that happens after the proxy step.
func _failure_keeps_authored_collision() -> void:
	var node := AssemblyCloseoutFixture.body(self, 512.0)
	node.linear_damp = 0.4
	var authored := CollisionShape3D.new()
	authored.name = "AuthoredShape"
	authored.shape = BoxShape3D.new()
	node.add_child(authored)
	var asm := _build(_definition_with([_control_slot(), _broken_slot()], 2), node)
	_check("X6_FAILURE_REPORTED", not asm.is_ready(), "state=%s" % asm.state_name())
	_check("X6_AUTHORED_SURVIVES_PROXY_FAILURE", is_instance_valid(authored)
			and authored.get_parent() == node,
			"valid=%s" % str(is_instance_valid(authored)))
	_check("X6_AUTHORED_NOT_DUPLICATED", _count_shapes(node) == 1,
			"shapes=%d" % _count_shapes(node))
	_check("X6_DAMP_RESTORED", is_equal_approx(node.linear_damp, 0.4),
			"linear_damp=%s" % str(node.linear_damp))
	node.free()


## 7. The exact shape count after a failed attempt followed by a clean one.
func _rebuild_with_proxy_does_not_double() -> void:
	var node := AssemblyCloseoutFixture.body(self, 480.0)
	_build(_definition_with([_control_slot(), _broken_slot()], 2), node)
	var count_after_fail := _count_shapes(node)
	var asm := _build(_definition_with([_control_slot()], 2), node)
	_check("X7_NO_DOUBLED_COLLISION", count_after_fail == 0 and _count_shapes(node) == 2,
			"after_failure=%d after_retry=%d" % [count_after_fail, _count_shapes(node)])
	_check("X7_RETRY_READY", asm.is_ready(), "state=%s" % asm.state_name())
	asm.teardown()
	node.free()


## 8. Definition-level rejection before any node exists.
func _all_control_disabled_with_proxy() -> void:
	var control := AssemblyCloseoutFixture.slot("ctl", "control",
			[VehicleCapabilities.CONTROL_YAW], [], [VehicleCapabilities.CH_YAW_TORQUE], false)
	var def := _definition_with([control], 2)
	var node := AssemblyCloseoutFixture.body(self, 400.0)
	var asm := _build(def, node)
	_check("X8_CONTROL_DISABLED_REJECTED", not asm.is_ready()
			and asm.error_codes().has("DEF_CONTROL_MODULES_DISABLED"),
			"codes=%s" % str(asm.error_codes()))
	_check("X8_NOTHING_CREATED", _count_shapes(node) == 0 and node.get_child_count() == 0,
			"children=%d" % node.get_child_count())
	asm.teardown()
	node.free()


## 9. §5-1: a required module is disabled while the PhysicalProfile is perfectly
## valid. The profile IS applied (profiles run before the dependency check), so the
## rollback has to undo it too — that is the part a "rejected early" implementation
## would get wrong.
func _required_module_disabled_with_valid_profile() -> void:
	var engine := AssemblyCloseoutFixture.slot("eng", "propulsion",
			[VehicleCapabilities.POWER_SHAFT], [], [], false)
	var driver := AssemblyCloseoutFixture.slot("drv", "thrust",
			[VehicleCapabilities.THRUST_FORWARD], [VehicleCapabilities.POWER_SHAFT], [])
	var def := _definition_with([_control_slot(), engine, driver], 0)
	var node := AssemblyCloseoutFixture.body(self, 1100.0)
	var asm := _build(def, node)
	_check("S1_REQUIRED_DISABLED_REJECTED", not asm.is_ready()
			and (asm.error_codes().has("ASSEMBLY_DEPENDENCY_DISABLED")
				or asm.error_codes().has("ASSEMBLY_DEPENDENCY_MISSING")),
			"codes=%s" % str(asm.error_codes()))
	_check("S1_PROFILE_UNDONE", is_equal_approx(node.mass, 1100.0),
			"mass=%s (profile wanted 800)" % str(node.mass))
	asm.teardown()
	node.free()


## 10. §5-7: a clean teardown followed by another assembly on the same body.
func _teardown_then_rebuild() -> void:
	var node := AssemblyCloseoutFixture.body(self, 700.0)
	var first := _build(_definition_with([_control_slot()], 2), node)
	var modules_first := first.module_count()
	var shapes_first := _count_shapes(node)
	first.teardown()
	var after_teardown := _count_shapes(node)
	var second := _build(_definition_with([_control_slot()], 2), node)
	_check("S7_TEARDOWN_THEN_REBUILD_READY", second.is_ready(),
			"state=%s codes=%s" % [second.state_name(), str(second.error_codes())])
	_check("S7_TEARDOWN_CLEARED_COLLISION", after_teardown == 0,
			"shapes after teardown=%d" % after_teardown)
	_check("S7_MODULE_COUNT_STABLE", second.module_count() == modules_first,
			"first=%d second=%d" % [modules_first, second.module_count()])
	_check("S7_SHAPE_COUNT_STABLE", _count_shapes(node) == shapes_first,
			"first=%d second=%d" % [shapes_first, _count_shapes(node)])
	second.teardown()
	node.free()


## 11. §5-8: repeated failures must not accumulate nodes or registrations, and the
## eventual success must look exactly like a first-time success.
func _repeated_failures_then_success() -> void:
	var node := AssemblyCloseoutFixture.body(self, 900.0)
	for i: int in 3:
		_build(_definition_with([_control_slot(), _broken_slot()], 2), node)
	_check("S8_FAILURES_LEAVE_NOTHING", _count_shapes(node) == 0,
			"shapes after 3 failures=%d children=%d" % [_count_shapes(node), node.get_child_count()])
	var ok := _build(_definition_with([_control_slot()], 2), node)
	_check("S8_RECOVERY_READY", ok.is_ready(), "state=%s codes=%s"
			% [ok.state_name(), str(ok.error_codes())])
	_check("S8_NO_DUPLICATE_COLLISION", _count_shapes(node) == 2,
			"shapes=%d (expected exactly the proxy's 2)" % _count_shapes(node))
	_check("S8_NO_DUPLICATE_MODULES", ok.active_modules().size() == 2,
			"active=%d total=%d" % [ok.active_modules().size(), ok.module_count()])
	# A second teardown/build cycle must not grow anything either.
	ok.teardown()
	var again := _build(_definition_with([_control_slot()], 2), node)
	_check("S8_SECOND_CYCLE_STABLE", again.is_ready() and _count_shapes(node) == 2
			and again.active_modules().size() == 2,
			"state=%s shapes=%d active=%d" % [again.state_name(), _count_shapes(node),
				again.active_modules().size()])
	again.teardown()
	node.free()


# ------------------------------------------------------------------ helpers
func _control_slot() -> VehicleModuleInstanceSpec:
	return AssemblyCloseoutFixture.slot("ctl", "control",
			[VehicleCapabilities.CONTROL_YAW], [], [VehicleCapabilities.CH_YAW_TORQUE])


func _broken_slot() -> VehicleModuleInstanceSpec:
	var broken := AssemblyCloseoutFixture.slot("broken", "thrust",
			[VehicleCapabilities.THRUST_FORWARD], [], [])
	broken.spec.module_scene = load(AssemblyCloseoutFixture.FAILING_SCENE) as PackedScene
	return broken


## `proxy_shapes` = 0 disables the proxy (plain shapes profile from the fixture).
func _definition_with(slots: Array, proxy_shapes: int) -> VehicleDefinition:
	var typed: Array[VehicleModuleInstanceSpec] = []
	for entry: VehicleModuleInstanceSpec in slots:
		typed.append(entry)
	var def := AssemblyCloseoutFixture.definition(typed, true)
	def.physical_profile = PhysicalProfile.new()
	def.physical_profile.mass = 800.0
	if proxy_shapes > 0:
		var collision := CollisionProfile.new()
		collision.collision_id = &"cross_proxy"
		collision.proxy_scene = AssemblyCloseoutFixture.proxy_scene(proxy_shapes)
		def.collision_profile = collision
	return def


func _build(def: VehicleDefinition, node: RigidBody3D) -> VehicleAssembly:
	var asm := VehicleAssembly.new()
	asm.configure(def, node, null, null)
	asm.build()
	return asm


func _count_shapes(node: Node) -> int:
	var count := 0
	for child: Node in node.get_children():
		if child is CollisionShape3D:
			count += 1
		count += _count_shapes(child)
	return count


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if condition:
		print("CHECK %s PASS %s" % [name, detail])
	else:
		_fails += 1
		print("CHECK %s FAIL %s" % [name, detail])
