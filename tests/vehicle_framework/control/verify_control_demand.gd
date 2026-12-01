extends SceneTree

## Phase 2C-02 — VehicleControlDemand contract tests.
##
## Checks the parts that matter for the allocator downstream: absence is not 0,
## INVALID is distinguishable from UNAVAILABLE, unknown channels are refused,
## and a non-finite value can never enter the pipeline as a valid command.
##
##   & $godot --headless --fixed-fps 60 --path <proj> \
##       -s res://tests/vehicle_framework/control/verify_control_demand.gd

var _checks: int = 0
var _fails: int = 0


func _initialize() -> void:
	_test_defaults()
	_test_roundtrip()
	_test_unknown_channel()
	_test_nan_is_invalid()
	_test_mark_unavailable()
	_test_clear()
	_test_sanitize()
	_test_channel_vocabulary()
	_test_describe()
	_finish()


func _test_defaults() -> void:
	var demand := VehicleControlDemand.new()
	_check("DEMAND_DEFAULTS_UNAVAILABLE",
			demand.available_count() == 0 and not demand.has_any(),
			"available=%d" % demand.available_count())
	_check("DEMAND_DEFAULTS_FOUR_CHANNELS",
			VehicleControlDemand.channel_names().size() == VehicleControlDemand.CHANNEL_COUNT,
			"names=%d" % VehicleControlDemand.channel_names().size())
	_check("DEMAND_DEFAULTS_TICK_UNSTAMPED", demand.tick == -1, "tick=%d" % demand.tick)


func _test_roundtrip() -> void:
	var demand := VehicleControlDemand.new()
	demand.set_channel(VehicleControlDemand.CH_ROLL, 0.25)
	demand.set_channel(VehicleControlDemand.CH_PITCH, -0.5)
	demand.set_channel(VehicleControlDemand.CH_YAW, 0.75)
	demand.set_channel(VehicleControlDemand.CH_VERTICAL, 1.0)
	_check("DEMAND_ROUNDTRIP_VALUES",
			is_equal_approx(demand.get_channel(VehicleControlDemand.CH_ROLL), 0.25)
			and is_equal_approx(demand.get_channel(VehicleControlDemand.CH_PITCH), -0.5)
			and is_equal_approx(demand.get_channel(VehicleControlDemand.CH_YAW), 0.75)
			and is_equal_approx(demand.get_channel(VehicleControlDemand.CH_VERTICAL), 1.0),
			demand.describe())
	_check("DEMAND_ROUNDTRIP_VALIDITY", demand.available_count() == 4,
			"available=%d" % demand.available_count())
	_check("DEMAND_NEGATIVE_ALLOWED",
			demand.is_available(VehicleControlDemand.CH_PITCH) and demand.pitch < 0.0,
			"pitch=%.3f" % demand.pitch)


func _test_unknown_channel() -> void:
	var demand := VehicleControlDemand.new()
	var accepted: bool = demand.set_channel(&"thrust_vector", 1.0)
	_check("DEMAND_UNKNOWN_CHANNEL_REFUSED",
			not accepted and demand.available_count() == 0,
			"accepted=%s available=%d" % [accepted, demand.available_count()])
	_check("DEMAND_UNKNOWN_CHANNEL_READS_UNAVAILABLE",
			demand.validity_of(&"thrust_vector") == VehicleControlDemand.Validity.UNAVAILABLE,
			"validity=%s" % VehicleControlDemand.validity_name(demand.validity_of(&"thrust_vector")))


func _test_nan_is_invalid() -> void:
	var demand := VehicleControlDemand.new()
	demand.set_channel(VehicleControlDemand.CH_ROLL, 0.5)
	var accepted: bool = demand.set_channel(VehicleControlDemand.CH_PITCH, NAN)
	_check("DEMAND_NAN_RECORDED_AS_INVALID",
			accepted and demand.validity_of(VehicleControlDemand.CH_PITCH)
					== VehicleControlDemand.Validity.INVALID,
			"validity=%s" % VehicleControlDemand.validity_name(
					demand.validity_of(VehicleControlDemand.CH_PITCH)))
	_check("DEMAND_NAN_NOT_AVAILABLE",
			not demand.is_available(VehicleControlDemand.CH_PITCH),
			"available=%s" % demand.is_available(VehicleControlDemand.CH_PITCH))
	_check("DEMAND_NAN_DOES_NOT_POISON_OTHER_CHANNELS",
			demand.is_available(VehicleControlDemand.CH_ROLL)
			and is_equal_approx(demand.roll, 0.5),
			"roll=%.3f" % demand.roll)
	_check("DEMAND_INF_ALSO_INVALID",
			demand.set_channel(VehicleControlDemand.CH_YAW, INF)
			and demand.validity_of(VehicleControlDemand.CH_YAW) == VehicleControlDemand.Validity.INVALID,
			"validity=%s" % VehicleControlDemand.validity_name(
					demand.validity_of(VehicleControlDemand.CH_YAW)))


func _test_mark_unavailable() -> void:
	var demand := VehicleControlDemand.new()
	demand.set_channel(VehicleControlDemand.CH_VERTICAL, 0.8)
	demand.mark_unavailable(VehicleControlDemand.CH_VERTICAL)
	_check("DEMAND_MARK_UNAVAILABLE",
			demand.validity_of(VehicleControlDemand.CH_VERTICAL)
					== VehicleControlDemand.Validity.UNAVAILABLE
			and demand.available_count() == 0,
			"validity=%s" % VehicleControlDemand.validity_name(
					demand.validity_of(VehicleControlDemand.CH_VERTICAL)))


func _test_clear() -> void:
	var demand := VehicleControlDemand.new()
	demand.tick = 42
	demand.source = &"mouse_flight"
	demand.set_channel(VehicleControlDemand.CH_YAW, 0.3)
	demand.clear()
	_check("DEMAND_CLEAR_RESETS_ALL",
			demand.tick == -1 and demand.source == &""
			and demand.available_count() == 0
			and is_equal_approx(demand.yaw, 0.0),
			"tick=%d source=%s yaw=%.3f" % [demand.tick, demand.source, demand.yaw])


func _test_sanitize() -> void:
	var demand := VehicleControlDemand.new()
	demand.set_channel(VehicleControlDemand.CH_ROLL, 0.2)
	# Publish a valid value first, then overwrite the field directly, exactly
	# like a buggy producer that keeps the validity byte but writes garbage.
	demand.set_channel(VehicleControlDemand.CH_PITCH, 0.1)
	demand.pitch = NAN
	var demoted: int = demand.sanitize()
	_check("DEMAND_SANITIZE_DEMOTES_NAN",
			demoted == 1
			and demand.validity_of(VehicleControlDemand.CH_PITCH) == VehicleControlDemand.Validity.INVALID,
			"demoted=%d" % demoted)
	_check("DEMAND_SANITIZE_KEEPS_GOOD",
			demand.is_available(VehicleControlDemand.CH_ROLL),
			"roll_available=%s" % demand.is_available(VehicleControlDemand.CH_ROLL))
	_check("DEMAND_SANITIZE_CLEAN_RETURNS_ZERO", demand.sanitize() == 0,
			"second_pass=%d" % demand.sanitize())


func _test_channel_vocabulary() -> void:
	var index_ok := true
	var names: Array[StringName] = VehicleControlDemand.channel_names()
	for i in names.size():
		if VehicleControlDemand.channel_index(names[i]) != i:
			index_ok = false
	_check("DEMAND_CHANNEL_INDEX_MATCHES_NAMES", index_ok,
			"names=%s" % str(names))
	_check("DEMAND_VALIDITY_NAMES",
			VehicleControlDemand.validity_name(VehicleControlDemand.Validity.AVAILABLE) == "AVAILABLE"
			and VehicleControlDemand.validity_name(VehicleControlDemand.Validity.UNAVAILABLE) == "UNAVAILABLE"
			and VehicleControlDemand.validity_name(VehicleControlDemand.Validity.INVALID) == "INVALID",
			"ok")


func _test_describe() -> void:
	var demand := VehicleControlDemand.new()
	demand.tick = 7
	demand.source = &"test"
	demand.set_channel(VehicleControlDemand.CH_VERTICAL, 0.42)
	var text: String = demand.describe()
	_check("DEMAND_DESCRIBE_HAS_TICK_AND_CHANNELS",
			text.contains("tick=7") and text.contains("vertical=0.4200"),
			text)


func _check(name: String, condition: bool, detail: String = "") -> void:
	_checks += 1
	if not condition:
		_fails += 1
	print("DEMAND %s %s -> %s" % [name, detail, "PASS" if condition else "FAIL"])


func _finish() -> void:
	print("DEMAND_SUMMARY checks=%d fails=%d -> %s" % [
		_checks, _fails, "PASS" if _fails == 0 else "FAIL"])
	quit(0 if _fails == 0 else 1)
