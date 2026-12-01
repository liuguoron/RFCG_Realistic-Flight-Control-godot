extends SceneTree

## Static composition proof for the Phase 1.1 review:
##   * a helicopter, a quadrotor and a fixed wing can all be expressed with the
##     same definition + module-spec vocabulary;
##   * each one passes the compatibility validator with zero ERRORs;
##   * the visual rig map of each one resolves against a real scene;
##   * removing one module from a working definition produces the exact
##     diagnostic that is supposed to catch it.
##
## This is configuration validation only. Nothing here instantiates a vehicle,
## and no module moves a rigid body - module implementations arrive in Phase 2.

const Catalog := preload("res://vehicle/framework/catalog/module_catalog.gd")

var _checks: int = 0
var _fails: int = 0


func _initialize() -> void:
	_test_reference_definitions()
	_test_visual_resolution()
	_test_missing_power()
	_test_missing_channel_consumer()
	_test_unknown_capability_typo()
	_test_visual_optional_rules()
	_finish()


func _test_reference_definitions() -> void:
	for def: VehicleDefinition in Catalog.reference_definitions():
		var diag := ModuleCompatibilityValidator.validate(def)
		var errors := ModuleCompatibilityValidator.count_by_severity(diag, "ERROR")
		_check("CONFIG_%s_VALID" % String(def.vehicle_id).to_upper(),
				"tier=%s modules=%d errors=%d codes=%s" % [
					def.tier_name(), def.all_modules().size(), errors, str(_codes(diag))],
				errors == 0 and def.all_modules().size() >= 4)


func _test_visual_resolution() -> void:
	var scene := Catalog.visual_scene()
	if scene == null:
		_check("CONFIG_VISUAL_SCENE", "scene=null", false)
		return
	var visual := scene.instantiate()
	for def: VehicleDefinition in Catalog.reference_definitions():
		var diag := def.visual_rig_map.bind_all(visual)
		var errors := _severity_count(diag, "ERROR")
		_check("CONFIG_%s_VISUAL_BINDINGS" % String(def.vehicle_id).to_upper(),
				"errors=%d codes=%s" % [errors, str(_codes(diag))], errors == 0)
	visual.free()


func _test_missing_power() -> void:
	var def := Catalog.quadrotor_definition()
	def.propulsion_modules.clear()
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("CONFIG_QUAD_WITHOUT_MOTOR", "codes=%s" % str(_codes(diag)),
			_has_code(diag, "CAP_REQUIRED_MISSING") and not ModuleCompatibilityValidator.is_valid(diag))


func _test_missing_channel_consumer() -> void:
	var def := Catalog.fixed_wing_definition()
	# The ailerons/elevator/rudder are still written by the controller, but nothing
	# turns them into force any more. That is "written but never consumed", not
	# "consumed but never written".
	def.force_modules = [Catalog.get_spec(&"wing_lift")]
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("CONFIG_FIXEDWING_WITHOUT_SURFACES", "codes=%s" % str(_codes(diag)),
			_has_code(diag, "CHANNEL_UNCONSUMED") and not _has_code(diag, "CHANNEL_UNPROVIDED"))


func _test_unknown_capability_typo() -> void:
	var def := Catalog.mh6_definition()
	# The catalog caches its specs by id, so mutating one in place would poison
	# every later definition in this run. Work on a deep copy instead.
	var copy := Catalog.get_spec(&"main_rotor_lift").duplicate(true) as VehicleModuleSpec
	copy.provides.append(&"lift.collective_rotorr")
	def.force_modules = [copy]
	var diag := ModuleCompatibilityValidator.validate(def)
	_check("CONFIG_TYPO_DETECTED", "codes=%s" % str(_codes(diag)), _has_code(diag, "CAP_UNKNOWN"))


## Phase 1.1.1, item 3/4: the visual scene is optional, collision is not, and
## collision must never be sourced from the visual scene.
func _test_visual_optional_rules() -> void:
	# V1: no visual scene, no rig map, collision present -> structurally valid.
	var v1 := Catalog.mh6_definition()
	v1.visual_scene = null
	v1.visual_rig_map = null
	var s1 := v1.validate_structure()
	var d1 := ModuleCompatibilityValidator.validate(v1)
	_check("CONFIG_V1_NO_VISUAL_OK", "structure_codes=%s validator_errors=%d" % [
			str(_codes(s1)), _severity_count(d1, "ERROR")],
			s1.is_empty() and _severity_count(d1, "ERROR") == 0)

	# V2: visual scene with an EMPTY rig map is allowed (a static prop, a model
	# with nothing to animate).
	var v2 := Catalog.mh6_definition()
	v2.visual_rig_map = VisualRigMap.new()
	var s2 := v2.validate_structure()
	var d2 := ModuleCompatibilityValidator.validate(v2)
	_check("CONFIG_V2_EMPTY_RIG_MAP_OK", "structure_codes=%s validator_errors=%d" % [
			str(_codes(s2)), _severity_count(d2, "ERROR")],
			s2.is_empty() and _severity_count(d2, "ERROR") == 0)

	# V3: a visual scene with NO rig map is an error - nothing could be animated.
	var v3 := Catalog.mh6_definition()
	v3.visual_rig_map = null
	var s3 := v3.validate_structure()
	_check("CONFIG_V3_MISSING_RIG_MAP", "codes=%s" % str(_codes(s3)),
			_has_code(s3, "DEF_MISSING_RIG_MAP"))

	# V4: no visual scene but an independent collision definition -> valid.
	var v4 := Catalog.mh6_definition()
	v4.visual_scene = null
	v4.visual_rig_map = null
	var coll := CollisionProfile.new()
	coll.collision_id = &"box_only"
	var box := BoxShape3D.new()
	coll.shapes = [box]
	coll.transforms = [Transform3D.IDENTITY]
	v4.collision_profile = coll
	var s4 := v4.validate_structure()
	_check("CONFIG_V4_COLLISION_WITHOUT_VISUAL", "details=%s codes=%s" % [
			v4.collision_profile.describe(), str(_codes(s4))], s4.is_empty())

	# V5: no visual scene, rig map still references a binding that does not
	# resolve -> the map must not be applied and must not be reported as a
	# binding failure (there is no scene to resolve against).
	var v5 := Catalog.mh6_definition()
	v5.visual_scene = null
	var rig := VisualRigMap.new()
	rig.bindings = {&"rotor.main.spin": NodePath("NoSuchNode")}
	rig.required_bindings = [&"rotor.main.spin"]
	v5.visual_rig_map = rig
	var d5 := ModuleCompatibilityValidator.validate(v5)
	_check("CONFIG_V5_NO_VISUAL_BINDING_RUN", "codes=%s" % str(_codes(d5)),
			not _has_code(d5, "VISUAL_BINDING_MISSING")
			and _has_code(d5, "VISUAL_RIG_MAP_WITHOUT_SCENE"))

	# A vehicle with no collision at all must be rejected.
	var v6 := Catalog.mh6_definition()
	v6.collision_profile = null
	var s6 := v6.validate_structure()
	_check("CONFIG_V6_MISSING_COLLISION", "codes=%s" % str(_codes(s6)),
			_has_code(s6, "DEF_MISSING_COLLISION"))


func _check(name: String, detail: String, ok: bool) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("CONFIG %s %s -> %s" % [name, detail, "PASS" if ok else "FAIL"])


func _codes(diagnostics: Array[Dictionary]) -> Array[String]:
	var out: Array[String] = []
	for d: Dictionary in diagnostics:
		out.append(String(d.get("code", "")))
	return out


func _severity_count(diagnostics: Array[Dictionary], severity: String) -> int:
	var n := 0
	for d: Dictionary in diagnostics:
		if String(d.get("severity", "")) == severity:
			n += 1
	return n


func _has_code(diagnostics: Array[Dictionary], code: String) -> bool:
	return _codes(diagnostics).has(code)


func _finish() -> void:
	print("CONFIG SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_CONFIGS DONE checks=%d fails=%d" % [_checks, _fails])
	quit(0 if _fails == 0 else 1)
