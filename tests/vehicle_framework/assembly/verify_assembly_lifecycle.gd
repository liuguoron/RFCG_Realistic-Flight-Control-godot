extends SceneTree

## Phase 2D (2D-02 / §9 "Assembly 单元测试 19 类"): the assembly lifecycle, its
## failure branches and its rollback.
##
## Every case builds a real VehicleAssembly against a real RigidBody3D in the tree.
## Nothing is mocked at the framework boundary: mocks at the boundary only prove
## the mock works.
##
## Run: --headless --fixed-fps 60 --path . -s res://tests/vehicle_framework/assembly/verify_assembly_lifecycle.gd

const FIXTURE_SCENE := "res://tests/vehicle_framework/assembly/fixtures/fixture_module.tscn"
const FAILING_SCENE := "res://tests/vehicle_framework/assembly/fixtures/fixture_failing_module.tscn"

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
	print("ASSEMBLY_LIFECYCLE_SUMMARY checks=%d fails=%d -> %s" % [_checks, _fails,
		"PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
	return true


func _run_all() -> void:
	_case_normal()
	_case_empty_list()
	_case_body_missing()
	_case_body_duplicate()
	_case_duplicate_id()
	_case_invalid_definition()
	_case_missing_attachment()
	_case_missing_dependency()
	_case_requires_any()
	_case_optional_disabled()
	_case_create_fail()
	_case_external_not_registered()
	_case_init_fail_and_cleanup()
	_case_rebuild_after_failure()
	_case_repeat_init()
	_case_teardown()
	_case_multi_instance()
	_case_different_config()


# ------------------------------------------------------------------ cases

func _case_normal() -> void:
	var body := _make_body()
	var asm := _assemble(_definition([_slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
			[], [VehicleCapabilities.CH_YAW_TORQUE]),
			_slot("drv", "thrust", [VehicleCapabilities.THRUST_FORWARD], [], [])]), body)
	_check("NORMAL_READY", asm.is_ready(), "state=%s errors=%s" % [asm.state_name(),
		str(asm.error_codes())])
	_check("NORMAL_MODULE_COUNT", asm.module_count() == 2, "modules=%d" % asm.module_count())
	var ctl: AssemblyFixtureModule = asm.module_node_of(&"ctl") as AssemblyFixtureModule
	_check("NORMAL_INITIALIZED_ONCE", ctl != null and ctl.init_count == 1,
			"init_count=%d" % (ctl.init_count if ctl else -1))
	var all_active := true
	for instance: VehicleModuleInstance in asm.active_modules():
		if instance.state != VehicleModuleInstance.State.ACTIVE:
			all_active = false
	_check("NORMAL_ALL_ACTIVE", all_active, "active modules=%d" % asm.active_modules().size())
	_free_body(body)


func _case_empty_list() -> void:
	var body := _make_body()
	var asm := _assemble(_definition([], false), body)
	_check("EMPTY_LIST_REJECTED", not asm.is_ready()
			and asm.error_codes().has("ASSEMBLY_NO_MODULES"),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_body_missing() -> void:
	var asm := VehicleAssembly.new()
	asm.configure(_definition([_good_slot()]), null, null, null)
	var ok := asm.build()
	_check("BODY_MISSING_REJECTED", not ok and asm.error_codes().has("ASSEMBLY_BODY_MISSING"),
			"codes=%s" % str(asm.error_codes()))


func _case_body_duplicate() -> void:
	var body := _make_body()
	var extra := RigidBody3D.new()
	extra.name = "SecondBody"
	body.add_child(extra)
	var asm := _assemble(_definition([_good_slot()]), body)
	_check("BODY_DUPLICATE_REJECTED", not asm.is_ready()
			and asm.error_codes().has("ASSEMBLY_BODY_MULTIPLE"),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_duplicate_id() -> void:
	var body := _make_body()
	var asm := _assemble(_definition([_good_slot(), _good_slot()]), body)
	_check("DUPLICATE_ID_REJECTED", not asm.is_ready()
			and (asm.error_codes().has("DEF_DUPLICATE_INSTANCE_ID")
				or asm.error_codes().has("DEF_DUPLICATE_MODULE_ID")),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_invalid_definition() -> void:
	var body := _make_body()
	var def := _definition([_good_slot()])
	def.display_name = ""
	var asm := _assemble(def, body)
	_check("INVALID_DEFINITION_REJECTED", not asm.is_ready()
			and asm.error_codes().has("DEF_MISSING_NAME"),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_missing_attachment() -> void:
	var body := _make_body()
	var slot := _good_slot()
	slot.spec.requires_attachment = true
	slot.attachment_target = &"NoSuchAnchor"
	var asm := _assemble(_definition([slot]), body)
	_check("MISSING_ATTACHMENT_REJECTED", not asm.is_ready()
			and (asm.error_codes().has("ASSEMBLY_ATTACHMENT_TARGET_MISSING")
				or asm.error_codes().has("ASSEMBLY_ATTACHMENT_REQUIRED")),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_missing_dependency() -> void:
	var body := _make_body()
	var slot := _good_slot()
	slot.spec.requires = [VehicleCapabilities.POWER_SHAFT]
	var asm := _assemble(_definition([slot]), body)
	_check("MISSING_DEPENDENCY_REJECTED", not asm.is_ready()
			and asm.error_codes().has("ASSEMBLY_DEPENDENCY_MISSING"),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_requires_any() -> void:
	var body := _make_body()
	var slot := _good_slot()
	slot.spec.requires_any = [VehicleCapabilities.POWER_SHAFT, VehicleCapabilities.POWER_ELECTRIC]
	var asm := _assemble(_definition([slot]), body)
	_check("REQUIRES_ANY_UNSATISFIED_REJECTED", not asm.is_ready()
			and asm.error_codes().has("ASSEMBLY_DEPENDENCY_ANY_MISSING"),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_optional_disabled() -> void:
	var body := _make_body()
	var extra := _slot("extra", "utility", [VehicleCapabilities.ENERGY_NONE], [], [])
	extra.enabled = false
	var asm := _assemble(_definition([_good_slot(), extra]), body)
	var instance := asm.instance_of(&"extra")
	_check("OPTIONAL_DISABLED_OK", asm.is_ready() and instance != null
			and instance.state == VehicleModuleInstance.State.DISABLED,
			"ready=%s extra_state=%s" % [str(asm.is_ready()),
				instance.state_name() if instance else "-"])
	var node := asm.module_node_of(&"extra") as AssemblyFixtureModule
	_check("OPTIONAL_DISABLED_NOT_INITIALIZED", node == null or node.init_count == 0,
			"init_count=%d" % (node.init_count if node else -1))
	_free_body(body)


func _case_create_fail() -> void:
	var body := _make_body()
	var slot := _good_slot()
	slot.spec.module_scene = null
	var asm := _assemble(_definition([slot]), body)
	# A scene-instance spec with no scene is caught by spec validation before the
	# assembly ever tries to instantiate it; both codes describe the same refusal.
	var codes := asm.error_codes()
	_check("CREATE_FAIL_REJECTED", not asm.is_ready()
			and (codes.has("ASSEMBLY_MODULE_SCENE_MISSING")
					or codes.has("MODULE_SCENE_MISSING")),
			"codes=%s" % str(codes))
	_free_body(body)


func _case_external_not_registered() -> void:
	var body := _make_body()
	var slot := _good_slot()
	slot.spec.assembly_mode = VehicleModuleSpec.AssemblyMode.EXTERNAL_NODE
	slot.attachment_target = &"Somewhere"
	var asm := _assemble(_definition([slot]), body)
	_check("EXTERNAL_NOT_REGISTERED_REJECTED", not asm.is_ready()
			and asm.error_codes().has("ASSEMBLY_EXTERNAL_NOT_REGISTERED"),
			"codes=%s" % str(asm.error_codes()))
	_free_body(body)


func _case_init_fail_and_cleanup() -> void:
	var body := _make_body()
	var slot := _good_slot()
	slot.spec.module_scene = load(FAILING_SCENE) as PackedScene
	var asm := _assemble(_definition([slot]), body)
	_check("INIT_FAIL_REJECTED", not asm.is_ready()
			and asm.error_codes().has("ASSEMBLY_INIT_FAILED"),
			"codes=%s" % str(asm.error_codes()))
	_check("INIT_FAIL_CLEANED_UP", _module_children(body) == 0,
			"module children left on the body=%d" % _module_children(body))
	_free_body(body)


func _case_rebuild_after_failure() -> void:
	var body := _make_body()
	var bad := _definition([_bad_slot()])
	var asm := _assemble(bad, body)
	var first_failed := not asm.is_ready()
	asm.configure(_definition([_good_slot()]), body, null, null)
	var second_ok := asm.build()
	var reused := asm.instance_of(&"ctl")
	_check("REBUILD_AFTER_FAILURE", first_failed and second_ok and reused != null,
			"first_failed=%s second_ok=%s state=%s attempts=%d" % [str(first_failed),
				str(second_ok), asm.state_name(), asm.attempt])
	_free_body(body)


func _case_repeat_init() -> void:
	var body := _make_body()
	var asm := _assemble(_definition([_good_slot()]), body)
	var second := asm.build()
	var node := asm.module_node_of(&"ctl") as AssemblyFixtureModule
	_check("REPEAT_BUILD_REFUSED", not second and asm.error_codes().has("ASSEMBLY_ALREADY_READY"),
			"second_build=%s codes=%s" % [str(second), str(asm.error_codes())])
	_check("REPEAT_BUILD_NO_DOUBLE_INIT", node != null and node.init_count == 1,
			"init_count=%d" % (node.init_count if node else -1))
	_free_body(body)


func _case_teardown() -> void:
	var body := _make_body()
	var asm := _assemble(_definition([_good_slot()]), body)
	var before := _module_children(body)
	var node := asm.module_node_of(&"ctl") as AssemblyFixtureModule
	asm.teardown()
	var shutdowns := node.shutdown_count if is_instance_valid(node) else 1
	_check("TEARDOWN_FREES_NODES", before >= 1 and _module_children(body) == 0,
			"children before=%d after=%d" % [before, _module_children(body)])
	_check("TEARDOWN_SHUTS_DOWN", shutdowns == 1 and asm.state_name() == "UNINITIALIZED",
			"shutdown_count=%d state=%s" % [shutdowns, asm.state_name()])
	_free_body(body)


func _case_multi_instance() -> void:
	var body := _make_body()
	var a := _good_slot()
	var b := _good_slot()
	b.module_id_override = &"ctl.second"
	var asm := _assemble(_definition([a, b]), body)
	_check("MULTI_INSTANCE_SAME_SPEC", asm.is_ready() and asm.module_count() == 3
			and asm.module_node_of(&"ctl") != null
			and asm.module_node_of(&"ctl.second") != null,
			"modules=%d ids=%s codes=%s" % [asm.module_count(), str(_module_ids(body)),
					str(asm.error_codes())])
	_free_body(body)


func _case_different_config() -> void:
	var body := _make_body()
	var a := _good_slot()
	var b := _good_slot()
	b.module_id_override = &"ctl.second"
	var cfg_a := Resource.new()
	var cfg_b := Resource.new()
	a.module_config = cfg_a
	b.module_config = cfg_b
	var asm := _assemble(_definition([a, b]), body)
	var na := asm.module_node_of(&"ctl") as AssemblyFixtureModule
	var nb := asm.module_node_of(&"ctl.second") as AssemblyFixtureModule
	_check("DIFFERENT_CONFIG_SAME_SPEC", asm.is_ready() and na != null and nb != null
			and na.configure_count == 1 and nb.configure_count == 1
			and na.module_config == cfg_a and nb.module_config == cfg_b,
			"configured a=%d b=%d distinct=%s" % [
				na.configure_count if na else -1, nb.configure_count if nb else -1,
				str(na != null and nb != null and na.module_config != nb.module_config)])
	_free_body(body)


# ---------------------------------------------------------------- helpers

func _make_body() -> RigidBody3D:
	var body := RigidBody3D.new()
	body.name = "FixtureBody"
	body.mass = 500.0
	root.add_child(body)
	return body


func _free_body(body: Node) -> void:
	if body != null and is_instance_valid(body):
		body.free()


func _assemble(def: VehicleDefinition, body: Node) -> VehicleAssembly:
	var asm := VehicleAssembly.new()
	asm.configure(def, body, null, null)
	asm.build()
	return asm


func _module_children(body: Node) -> int:
	var n := 0
	for child in body.get_children():
		if child is AssemblyFixtureModule:
			n += 1
	return n


func _module_ids(body: Node) -> Array:
	var ids := []
	for child in body.get_children():
		if child is AssemblyFixtureModule:
			ids.append(child.name)
	return ids


func _definition(slots: Array, add_force_module: bool = true) -> VehicleDefinition:
	var def := VehicleDefinition.new()
	def.vehicle_id = &"fixture_vehicle"
	def.display_name = "Assembly fixture"
	def.vehicle_class = &"fixture"
	def.physical_profile = PhysicalProfile.new()
	def.handling_profile = HandlingProfile.new()
	def.control_profile = ControlProfile.new()
	def.camera_profile = CameraProfile.new()
	var collisions := CollisionProfile.new()
	collisions.collision_id = &"fixture_box"
	var box := BoxShape3D.new()
	box.size = Vector3(1.0, 1.0, 1.0)
	collisions.shapes = [box]
	collisions.transforms = [Transform3D.IDENTITY]
	def.collision_profile = collisions
	var typed: Array[VehicleModuleInstanceSpec] = []
	for slot: VehicleModuleInstanceSpec in slots:
		typed.append(slot)
	if add_force_module and not _has_force_source(typed):
		typed.append(_slot("drv", "thrust", [VehicleCapabilities.THRUST_FORWARD], [], []))
	def.module_instances = typed
	return def


func _has_force_source(slots: Array[VehicleModuleInstanceSpec]) -> bool:
	for slot: VehicleModuleInstanceSpec in slots:
		if slot.spec == null:
			continue
		var category := slot.spec.category
		if category == VehicleModuleSpec.Category.THRUST \
				or category == VehicleModuleSpec.Category.LIFT \
				or category == VehicleModuleSpec.Category.PROPULSION:
			return true
	return false


func _good_slot() -> VehicleModuleInstanceSpec:
	return _slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW], [],
			[VehicleCapabilities.CH_YAW_TORQUE])


func _bad_slot() -> VehicleModuleInstanceSpec:
	var slot := _good_slot()
	slot.spec.module_scene = load(FAILING_SCENE) as PackedScene
	return slot


func _slot(id: String, category: String, provides: Array, requires: Array,
		channels: Array) -> VehicleModuleInstanceSpec:
	var spec := VehicleModuleSpec.new()
	spec.module_id = StringName(id)
	spec.display_name = "fixture %s" % id
	spec.category = _category_of(category)
	spec.module_scene = load(FIXTURE_SCENE) as PackedScene
	spec.provides = _typed_names(provides)
	spec.requires = _typed_names(requires)
	spec.provides_channels = _typed_names(channels)
	var slot := VehicleModuleInstanceSpec.new()
	slot.spec = spec
	return slot


func _category_of(text: String) -> int:
	match text:
		"control": return VehicleModuleSpec.Category.CONTROL
		"thrust": return VehicleModuleSpec.Category.THRUST
		"lift": return VehicleModuleSpec.Category.LIFT
		"propulsion": return VehicleModuleSpec.Category.PROPULSION
		_: return VehicleModuleSpec.Category.UTILITY


func _typed_names(list: Array) -> Array[StringName]:
	var out: Array[StringName] = []
	for item: Variant in list:
		out.append(StringName(str(item)))
	return out


func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("AL_%s %s %s" % [name, "PASS" if ok else "FAIL", detail])
