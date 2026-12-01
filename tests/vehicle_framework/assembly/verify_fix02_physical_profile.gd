extends SceneTree

## Phase 2D closeout FIX-02 — an invalid PhysicalProfile must never reach runtime.
##
## Before the fix the assembly read `mass`, `damping` and `gravity_scale` straight
## out of the profile, so `mass = -5` produced a body with negative mass and Godot
## silently behaved like an infinite-mass object. The rule now: validate first,
## reject the definition, and leave the body exactly as authored.
##
## The "body unchanged" assertions matter as much as the code assertions: a fix
## that rejects the build but has already written half the values would still be a
## defect.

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
	print("FIX02_SUMMARY checks=%d fails=%d -> %s" % [_checks, _fails,
		"PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
	return true


func _run_all() -> void:
	_case_negative_mass()
	_case_negative_inertia()
	_case_negative_gravity()
	_case_negative_damping()
	_case_zero_values_allowed()
	_case_missing_profile()
	_case_message_is_specific()
	_case_body_untouched_on_reject()


func _case_negative_mass() -> void:
	var profile := PhysicalProfile.new()
	profile.mass = -5.0
	_expect_rejected("F02_NEGATIVE_MASS_REJECTED", profile, "PHYS_MASS_NEGATIVE")


func _case_negative_inertia() -> void:
	var profile := PhysicalProfile.new()
	profile.inertia = Vector3(1.0, -2.0, 3.0)
	_expect_rejected("F02_NEGATIVE_INERTIA_REJECTED", profile, "PHYS_INERTIA_NEGATIVE")


func _case_negative_gravity() -> void:
	var profile := PhysicalProfile.new()
	profile.gravity_scale = -1.0
	_expect_rejected("F02_NEGATIVE_GRAVITY_REJECTED", profile, "PHYS_GRAVITY_NEGATIVE")


func _case_negative_damping() -> void:
	var linear := PhysicalProfile.new()
	linear.linear_damp = -0.5
	_expect_rejected("F02_NEGATIVE_LINEAR_DAMP_REJECTED", linear, "PHYS_DAMP_NEGATIVE")
	var angular := PhysicalProfile.new()
	angular.angular_damp = -0.25
	_expect_rejected("F02_NEGATIVE_ANGULAR_DAMP_REJECTED", angular, "PHYS_DAMP_NEGATIVE")


func _case_zero_values_allowed() -> void:
	# Zero is not "invalid": in this contract 0 means "leave the body's value alone".
	# A validator that rejected zero would break every definition that only cares
	# about mass.
	var profile := PhysicalProfile.new()
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE])])
	def.physical_profile = profile
	var node := AssemblyCloseoutFixture.body(self, 750.0)
	var asm := VehicleAssembly.new()
	asm.configure(def, node, null, null)
	var ready := asm.build()
	_check("F02_ZERO_VALUES_ALLOWED", ready, "state=%s codes=%s"
			% [asm.state_name(), str(asm.error_codes())])
	_check("F02_ZERO_KEEPS_BODY_MASS", is_equal_approx(node.mass, 750.0),
			"mass=%s" % str(node.mass))
	_cleanup(asm, node)


func _case_missing_profile() -> void:
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE])])
	def.physical_profile = null
	var node := AssemblyCloseoutFixture.body(self, 750.0)
	var asm := VehicleAssembly.new()
	asm.configure(def, node, null, null)
	var ready := asm.build()
	_check("F02_MISSING_PROFILE_REJECTED", not ready
			and asm.error_codes().has("DEF_MISSING_PROFILE"),
			"codes=%s" % str(asm.error_codes()))
	_cleanup(asm, node)


func _case_message_is_specific() -> void:
	# "Invalid configuration" would be useless; the message has to name the field
	# and the offending value so a designer can fix the .tres without a debugger.
	var profile := PhysicalProfile.new()
	profile.mass = -12.5
	var def := _definition_with(profile)
	var problems: Array[Dictionary] = def.validate_structure()
	var text := ""
	for problem: Dictionary in problems:
		if String(problem.get("code", "")) == "PHYS_MASS_NEGATIVE":
			text = String(problem.get("message", ""))
	_check("F02_MESSAGE_NAMES_FIELD_AND_VALUE",
			text.contains("mass") and text.contains("12.5"),
			"message=%s" % text)


func _case_body_untouched_on_reject() -> void:
	var profile := PhysicalProfile.new()
	profile.mass = -5.0
	profile.linear_damp = 3.0
	profile.gravity_scale = 2.0
	var def := _definition_with(profile)
	var node := AssemblyCloseoutFixture.body(self, 1234.0)
	node.linear_damp = 0.75
	node.gravity_scale = 1.0
	var asm := VehicleAssembly.new()
	asm.configure(def, node, null, null)
	var ready := asm.build()
	_check("F02_REJECTED_BEFORE_RUNTIME", not ready, "state=%s" % asm.state_name())
	_check("F02_BODY_MASS_UNTOUCHED", is_equal_approx(node.mass, 1234.0),
			"mass=%s" % str(node.mass))
	_check("F02_BODY_DAMP_UNTOUCHED", is_equal_approx(node.linear_damp, 0.75),
			"linear_damp=%s" % str(node.linear_damp))
	_check("F02_BODY_GRAVITY_UNTOUCHED", is_equal_approx(node.gravity_scale, 1.0),
			"gravity_scale=%s" % str(node.gravity_scale))
	_cleanup(asm, node)


# ------------------------------------------------------------------ helpers

func _definition_with(profile: PhysicalProfile) -> VehicleDefinition:
	var def := AssemblyCloseoutFixture.definition([
		AssemblyCloseoutFixture.slot("ctl", "control", [VehicleCapabilities.CONTROL_YAW],
				[], [VehicleCapabilities.CH_YAW_TORQUE])])
	def.physical_profile = profile
	return def


func _expect_rejected(name: String, profile: PhysicalProfile, code: String) -> void:
	var def := _definition_with(profile)
	var problems: Array[Dictionary] = def.validate_structure()
	var found := false
	for problem: Dictionary in problems:
		if String(problem.get("code", "")) == code:
			found = true
	_check(name, found, "codes=%s" % str(_codes_of(problems)))


func _codes_of(problems: Array[Dictionary]) -> PackedStringArray:
	var out := PackedStringArray()
	for problem: Dictionary in problems:
		out.append(String(problem.get("code", "")))
	return out


func _cleanup(asm: VehicleAssembly, node: Node) -> void:
	if asm != null:
		asm.teardown()
	if node != null and is_instance_valid(node):
		node.free()


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if condition:
		print("CHECK %s PASS %s" % [name, detail])
	else:
		_fails += 1
		print("CHECK %s FAIL %s" % [name, detail])
