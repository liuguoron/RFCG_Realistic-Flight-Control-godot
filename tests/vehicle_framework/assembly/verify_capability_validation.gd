extends SceneTree
## Phase 2D-04: capability and dependency validation.
##
## One case per failure mode the assembler must name. The point is not that the
## build fails (a generic "assembly failed" would pass that), but that the
## diagnostic identifies the module, the capability and the reason.

const FIXTURE_SCENE := "res://tests/vehicle_framework/assembly/fixtures/fixture_module.tscn"

var _checks: int = 0
var _fails: int = 0
var _done: bool = false


func _physics_process(_delta: float) -> bool:
	if _done:
		return true
	_done = true
	_case_missing_dependency()
	_case_disabled_provider()
	_case_requires_any()
	_case_conflict()
	_case_multi_provider_warning()
	_case_cycle()
	_case_channel_unprovided()
	_case_unknown_capability()

	print("")
	print("CAPABILITY_SUMMARY checks=%d fails=%d -> %s" % [
			_checks, _fails, "PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
	return true


# ---------------------------------------------------------------- cases

func _case_missing_dependency() -> void:
	var consumer := _slot("consumer", "thrust", [], [&"test.cap.power"], [])
	var asm := _assemble([consumer])
	var message := _message_for(asm, "ASSEMBLY_DEPENDENCY_MISSING")
	_run("CAP_DEP_MISSING", asm.error_codes().has("ASSEMBLY_DEPENDENCY_MISSING") and not asm.is_ready(),
			"codes=%s" % str(asm.error_codes()))
	_run("CAP_DEP_MISSING_NAMES_MODULE", message.contains("consumer"), "message=%s" % message)
	_run("CAP_DEP_MISSING_NAMES_CAPABILITY", message.contains("test.cap.power"),
			"message=%s" % message)


func _case_disabled_provider() -> void:
	var provider := _slot("provider", "propulsion", [&"test.cap.power"], [], [])
	provider.enabled = false
	var consumer := _slot("consumer", "thrust", [], [&"test.cap.power"], [])
	var asm := _assemble([provider, consumer])
	var message := _message_for(asm, "ASSEMBLY_DEPENDENCY_DISABLED")
	_run("CAP_DEP_DISABLED", asm.error_codes().has("ASSEMBLY_DEPENDENCY_DISABLED") and not asm.is_ready(),
			"codes=%s" % str(asm.error_codes()))
	_run("CAP_DEP_DISABLED_EXPLAINS", message.contains("disabled") and message.contains("test.cap.power"),
			"message=%s" % message)


func _case_requires_any() -> void:
	var consumer := _slot("consumer", "thrust", [], [], [])
	consumer.spec.requires_any = _names([&"test.cap.solar", &"test.cap.wind"])
	var asm := _assemble([consumer])
	_run("CAP_REQUIRES_ANY", asm.error_codes().has("ASSEMBLY_DEPENDENCY_ANY_MISSING")
			and not asm.is_ready(), "codes=%s" % str(asm.error_codes()))


func _case_conflict() -> void:
	var provider := _slot("provider", "propulsion", [&"test.cap.power"], [], [])
	var hater := _slot("hater", "thrust", [], [], [])
	hater.spec.conflicts = _names([&"test.cap.power"])
	var asm := _assemble([provider, hater])
	_run("CAP_CONFLICT", asm.error_codes().has("ASSEMBLY_CONFLICT") and not asm.is_ready(),
			"codes=%s" % str(asm.error_codes()))


func _case_multi_provider_warning() -> void:
	var a := _slot("provider_a", "propulsion", [&"test.cap.power"], [], [])
	var b := _slot("provider_b", "propulsion", [&"test.cap.power"], [], [])
	var asm := _assemble([a, b])
	var warnings := 0
	for row: Dictionary in asm.diagnostics:
		if String(row.get("code", "")) == "ASSEMBLY_CAPABILITY_MULTI_PROVIDER" \
				and String(row.get("severity", "")) == "WARNING":
			warnings += 1
	_run("CAP_MULTI_PROVIDER_WARNING", warnings > 0, "warnings=%d codes=%s" % [
			warnings, str(asm.error_codes())])
	_run("CAP_MULTI_PROVIDER_NOT_FATAL", asm.is_ready(),
			"ready=%s codes=%s" % [asm.is_ready(), str(asm.error_codes())])


func _case_cycle() -> void:
	var a := _slot("cycle_a", "propulsion", [&"test.cap.a"], [&"test.cap.b"], [])
	var b := _slot("cycle_b", "propulsion", [&"test.cap.b"], [&"test.cap.a"], [])
	var asm := _assemble([a, b])
	_run("CAP_CYCLE", asm.error_codes().has("ASSEMBLY_DEPENDENCY_CYCLE") and not asm.is_ready(),
			"codes=%s" % str(asm.error_codes()))


func _case_channel_unprovided() -> void:
	var reader := _slot("reader", "thrust", [], [], [])
	reader.spec.requires_channels = _names([VehicleCapabilities.CH_MOTOR_MIX_0])
	var asm := _assemble([reader])
	_run("CAP_CHANNEL_UNPROVIDED", asm.error_codes().has("ASSEMBLY_CHANNEL_UNPROVIDED")
			and not asm.is_ready(), "codes=%s" % str(asm.error_codes()))


func _case_unknown_capability() -> void:
	var consumer := _slot("consumer", "thrust", [], [&"not.a.real.capability"], [])
	var asm := _assemble([consumer])
	var warned := false
	for row: Dictionary in asm.diagnostics:
		if String(row.get("code", "")) == "ASSEMBLY_CAP_UNKNOWN":
			warned = true
	_run("CAP_UNKNOWN_WARNED", warned, "codes=%s" % str(asm.error_codes()))


# ---------------------------------------------------------------- helpers

func _assemble(slots: Array) -> VehicleAssembly:
	var body := RigidBody3D.new()
	body.name = "CapBody"
	body.mass = 500.0
	root.add_child(body)
	var asm := VehicleAssembly.new()
	asm.configure(_definition(slots), body, body)
	asm.build()
	body.queue_free()
	return asm


func _definition(slots: Array) -> VehicleDefinition:
	var def := VehicleDefinition.new()
	def.vehicle_id = &"cap_fixture"
	def.display_name = "Capability fixture"
	def.vehicle_class = &"fixture"
	def.physical_profile = PhysicalProfile.new()
	def.handling_profile = HandlingProfile.new()
	def.control_profile = ControlProfile.new()
	def.camera_profile = CameraProfile.new()
	var collisions := CollisionProfile.new()
	collisions.collision_id = &"box"
	var box := BoxShape3D.new()
	collisions.shapes = [box]
	collisions.transforms = [Transform3D.IDENTITY]
	def.collision_profile = collisions

	var typed: Array[VehicleModuleInstanceSpec] = []
	# Every definition carries one control slot so DEF_NO_CONTROL_MODULE never
	# masks the capability diagnostic under test.
	typed.append(_slot("base_ctl", "control", [VehicleCapabilities.CONTROL_YAW], [],
			[VehicleCapabilities.CH_YAW_TORQUE]))
	for slot: VehicleModuleInstanceSpec in slots:
		typed.append(slot)
	# ... and a force source, so DEF_NO_FORCE_SOURCE stays out of the way too.
	var has_force := false
	for slot: VehicleModuleInstanceSpec in typed:
		var category: int = slot.spec.category
		if category == VehicleModuleSpec.Category.THRUST \
				or category == VehicleModuleSpec.Category.LIFT:
			has_force = true
	if not has_force:
		typed.append(_slot("base_thrust", "thrust", [VehicleCapabilities.THRUST_FORWARD], [], []))
	def.module_instances = typed
	return def


func _slot(id: String, category: String, provides: Array, requires: Array,
		channels: Array) -> VehicleModuleInstanceSpec:
	var spec := VehicleModuleSpec.new()
	spec.module_id = StringName(id)
	spec.display_name = "fixture %s" % id
	spec.category = _category_of(category)
	spec.module_scene = load(FIXTURE_SCENE) as PackedScene
	spec.provides = _names(provides)
	if spec.provides.is_empty():
		# An empty capability set is itself a spec error (MOD_NO_CAPABILITY), which
		# would hide the dependency diagnostic under test. Every fixture module
		# therefore offers one inert capability of its own.
		spec.provides = _names([StringName("test.cap.%s" % id)])
	spec.requires = _names(requires)
	spec.provides_channels = _names(channels)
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


func _names(list: Array) -> Array[StringName]:
	var out: Array[StringName] = []
	for item: Variant in list:
		out.append(StringName(item))
	return out


func _message_for(asm: VehicleAssembly, code: String) -> String:
	for row: Dictionary in asm.diagnostics:
		if String(row.get("code", "")) == code:
			return String(row.get("message", ""))
	return ""


func _run(name: String, ok: bool, detail: String = "") -> void:
	_checks += 1
	if ok:
		print("CV_%s PASS %s" % [name, detail])
	else:
		_fails += 1
		print("CV_%s FAIL %s" % [name, detail])
