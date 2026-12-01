extends SceneTree

## Phase 2D closeout FIX-01 — disabled modules must not satisfy requirements.
##
## The defect: `VehicleDefinition.validate_structure()` counted a module by
## category alone, so a vehicle whose only control module was `enabled = false`
## still passed validation and could reach READY with nothing steering it.
##
## Each case builds a real definition + a real RigidBody3D and asks the assembly
## to assemble it; the assertion is on the DIAGNOSTIC CODE, not just on
## "not ready", because "not ready for some other reason" is exactly the kind of
## false pass this fix is about.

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
	print("FIX01_SUMMARY checks=%d fails=%d -> %s" % [_checks, _fails,
		"PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
	return true


func _run_all() -> void:
	_case_all_control_disabled()
	_case_all_force_disabled()
	_case_all_propulsion_disabled()
	_case_control_without_force()
	_case_optional_disabled_allowed()
	_case_enabled_requires_disabled()
	_case_control_profile_names_disabled()
	_case_assist_profile_names_disabled()


func _case_all_control_disabled() -> void:
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE], false)])
	var asm := _assemble(def)
	_check("F01_CONTROL_DISABLED_REJECTED", not asm.is_ready()
			and asm.error_codes().has("DEF_CONTROL_MODULES_DISABLED"),
			"codes=%s" % str(asm.error_codes()))
	_check("F01_CONTROL_DISABLED_NOT_MISREPORTED_AS_MISSING",
			not asm.error_codes().has("DEF_NO_CONTROL_MODULE"),
			"codes=%s" % str(asm.error_codes()))
	_cleanup(asm)


func _case_all_force_disabled() -> void:
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE]),
		AssemblyCloseoutFixture.slot("drv", "thrust", [VehicleCapabilities.THRUST_FORWARD],
				[], [], false)], false)
	var asm := _assemble(def)
	_check("F01_FORCE_DISABLED_REJECTED", not asm.is_ready()
			and asm.error_codes().has("DEF_FORCE_MODULES_DISABLED"),
			"codes=%s" % str(asm.error_codes()))
	_cleanup(asm)


func _case_all_propulsion_disabled() -> void:
	# No force module at all and the only propulsion slot is disabled: nothing can
	# produce a force, so this must be rejected. It is rejected by the generic
	# rule, not by "propulsion is mandatory for every vehicle".
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE]),
		AssemblyCloseoutFixture.slot("eng", "propulsion", [VehicleCapabilities.POWER_SHAFT],
				[], [], false)], false)
	var asm := _assemble(def)
	_check("F01_PROPULSION_DISABLED_NO_FORCE_REJECTED", not asm.is_ready()
			and asm.error_codes().has("DEF_NO_FORCE_SOURCE"),
			"codes=%s" % str(asm.error_codes()))
	_cleanup(asm)


func _case_control_without_force() -> void:
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE])], false)
	var asm := _assemble(def)
	_check("F01_CONTROL_WITHOUT_FORCE_REJECTED", not asm.is_ready()
			and asm.error_codes().has("DEF_NO_FORCE_SOURCE"),
			"codes=%s" % str(asm.error_codes()))
	_cleanup(asm)


func _case_optional_disabled_allowed() -> void:
	# A disabled ASSIST module is a legitimate configuration: it must neither fail
	# the definition nor stop the vehicle from assembling.
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE]),
		AssemblyCloseoutFixture.slot("assist", "assist", [VehicleCapabilities.ASSIST_STABILITY],
				[], [], false)])
	var asm := _assemble(def)
	_check("F01_OPTIONAL_DISABLED_ALLOWED", asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(asm.error_codes())])
	# Disabled slots are still RECORDED (so "provider exists but is disabled" can be
	# reported later), but exactly two modules may be running.
	_check("F01_DISABLED_SLOT_NOT_ACTIVE", asm.active_modules().size() == 2,
			"active=%d total=%d" % [asm.active_modules().size(), asm.module_count()])
	var disabled: VehicleModuleInstance = asm.instance_of(&"assist")
	_check("F01_DISABLED_SLOT_STATE", disabled != null
			and disabled.state == VehicleModuleInstance.State.DISABLED,
			"state=%s" % (disabled.state_name() if disabled else "missing"))
	_cleanup(asm)


func _case_enabled_requires_disabled() -> void:
	# Definition shape is legal (control + force present). The dependency only
	# shows up at assembly level: the enabled module needs power from a disabled
	# one, and that has to be an explicit error rather than a silent no-op.
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE]),
		AssemblyCloseoutFixture.slot("eng", "propulsion", [VehicleCapabilities.POWER_SHAFT],
				[], [], false),
		AssemblyCloseoutFixture.slot("drv", "thrust", [VehicleCapabilities.THRUST_FORWARD],
				[VehicleCapabilities.POWER_SHAFT], [])], false)
	var asm := _assemble(def)
	_check("F01_ENABLED_REQUIRES_DISABLED_REJECTED", not asm.is_ready(),
			"state=%s codes=%s" % [asm.state_name(), str(asm.error_codes())])
	_check("F01_DEPENDENCY_DISABLED_IS_EXPLICIT",
			asm.error_codes().has("ASSEMBLY_DEPENDENCY_DISABLED")
			or asm.error_codes().has("ASSEMBLY_DEPENDENCY_MISSING"),
			"codes=%s" % str(asm.error_codes()))
	_cleanup(asm)


## The enabled/disabled split must reach the CONTROL PROFILE too. Counting only
## enabled slots proves "something can steer", but the profile could still name a
## disabled one — passing every check while the vehicle has no active controller.
func _case_control_profile_names_disabled() -> void:
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl_on", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE]),
		AssemblyCloseoutFixture.slot("ctl_off", "control", [VehicleCapabilities.CONTROL_PITCH],
				[], [VehicleCapabilities.CH_CYCLIC_PITCH], false)])
	# The fixture points at the first control slot; aim it at the disabled one.
	def.control_profile.control_module_id = &"ctl_off"
	var problems := def.validate_structure()
	var codes := PackedStringArray()
	for problem: Dictionary in problems:
		codes.append(String(problem.get("code", "")))
	_check("F01_CONTROL_PROFILE_ON_DISABLED_REJECTED",
			codes.has("DEF_CONTROL_MODULE_DISABLED"), "codes=%s" % str(codes))
	_check("F01_CONTROL_PROFILE_ON_DISABLED_NOT_MISREPORTED",
			not codes.has("CTRL_UNKNOWN_MODULE"), "codes=%s" % str(codes))
	# The same definition with the profile aimed at the ENABLED slot must pass:
	# proves the rejection is about the target, not about having two control slots.
	# Only ERRORs count — a disabled control slot carries an INSTANCE_CONTROL_DISABLED
	# WARNING by design, and warnings do not stop an assembly.
	def.control_profile.control_module_id = &"ctl_on"
	_check("F01_CONTROL_PROFILE_ENABLED_IS_ACCEPTED",
			_error_codes(def).is_empty(), "codes=%s" % str(_error_codes(def)))


func _case_assist_profile_names_disabled() -> void:
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE]),
		AssemblyCloseoutFixture.slot("assist_on", "assist", [VehicleCapabilities.ASSIST_STABILITY],
				[], []),
		AssemblyCloseoutFixture.slot("assist_off", "assist", [VehicleCapabilities.ASSIST_HOVER],
				[], [], false)])
	var typed: Array[StringName] = [&"assist_off"]
	def.control_profile.assist_module_ids = typed
	var problems := def.validate_structure()
	var codes := PackedStringArray()
	for problem: Dictionary in problems:
		codes.append(String(problem.get("code", "")))
	_check("F01_ASSIST_PROFILE_ON_DISABLED_REJECTED",
			codes.has("DEF_ASSIST_MODULE_DISABLED"), "codes=%s" % str(codes))
	var enabled_ids: Array[StringName] = [&"assist_on"]
	def.control_profile.assist_module_ids = enabled_ids
	_check("F01_ENABLED_ASSIST_IS_ACCEPTED", _error_codes(def).is_empty(),
			"codes=%s" % str(_error_codes(def)))


## ERROR-severity codes only: a disabled slot legitimately emits a WARNING.
func _error_codes(def: VehicleDefinition) -> PackedStringArray:
	var out := PackedStringArray()
	for problem: Dictionary in def.validate_structure():
		if String(problem.get("severity", "ERROR")) == "ERROR":
			out.append(String(problem.get("code", "")))
	return out


# ------------------------------------------------------------------ helpers

func _assemble(def: VehicleDefinition) -> VehicleAssembly:
	var node := AssemblyCloseoutFixture.body(self)
	var asm := VehicleAssembly.new()
	asm.configure(def, node, null, null)
	asm.build()
	return asm


func _cleanup(asm: VehicleAssembly) -> void:
	if asm != null:
		asm.teardown()
		var node: Node = asm.body_owner
		if node != null and is_instance_valid(node):
			node.free()


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if condition:
		print("CHECK %s PASS %s" % [name, detail])
	else:
		_fails += 1
		print("CHECK %s FAIL %s" % [name, detail])
