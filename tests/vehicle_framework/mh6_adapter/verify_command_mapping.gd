extends SceneTree

## Phase 2A - Command adapter contract test.
##
## Two layers:
##   1. pure sign tests on `rotation_from_keyboard`, so the axis convention is
##      pinned down without any flight;
##   2. live tests against a real MH-6: the real input path is driven with
##      `Input.action_press`, the adapter maps what the controller published, and
##      the airframe's own response is used to prove the sign is right (nose up
##      command -> pitch angle up, and so on).
##
## Also covers the deliberate semantic gaps: mouse flight must NOT be remapped to
## normalised axes, precision still maps, and a scheme switch shows up as a
## derived mode request.
##
## Run: --headless --fixed-fps 60 -s res://tests/vehicle_framework/mh6_adapter/verify_command_mapping.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"
const START_ALT := 400.0
const SETTLE_MAX_FRAMES := 900

var _fails: int = 0
var _checks: int = 0
var _level: Node3D
var _body: MMTHeliBody
var _ctrl: MMTHeliPlayerController
var _adapter: MH6CommandAdapter
var _phase: String = "boot"
var _frame: int = 0
var _phase_frame: int = 0
var _pitch_before: float = 0.0
var _yaw_rate_before: float = 0.0
var _roll_before: float = 0.0
var _pitch_cmd: float = 0.0
var _yaw_cmd: float = 0.0
var _roll_cmd: float = 0.0
var _outcome_mapped: int = 0
var _outcome_idle: int = 0
var _mouse_request: StringName = &""
var _keyboard_request: StringName = &""


func _initialize() -> void:
	print("COMMAND_ADAPTER godot=%s" % Engine.get_version_info()["string"])
	_test_pure_signs()
	var packed: PackedScene = load(LEVEL) as PackedScene
	_level = packed.instantiate() as Node3D
	root.add_child(_level)


func _physics_process(_delta: float) -> bool:
	_frame += 1
	_phase_frame += 1
	match _phase:
		"boot":
			if _bind_live():
				_boot_aircraft()
				_next("settle")
		"settle":
			_produce()
			if _settled() or _phase_frame > SETTLE_MAX_FRAMES:
				_check("CMD_SETTLED", _settled(), "alt=%.2f vy=%.2f mode=%d frames=%d" % [
					_body.global_position.y, _body.linear_velocity.y,
					_body.input_mixer.altitude.mode, _phase_frame])
				_next("pitch")
		"pitch":
			Input.action_press("pitch_fwd")
			var m: MH6AdapterTypes.CommandMapping = _produce()
			_pitch_cmd = m.command.rotation.x
			if _phase_frame == 1:
				_pitch_before = _pitch_angle()
			if _phase_frame == 45:
				_after_pitch()
				_next("release1")
		"release1":
			if _phase_frame == 1:
				Input.action_release("pitch_fwd")
			_produce()
			if _phase_frame >= 20:
				_next("recover1")
		"recover1":
			_produce()
			if _recovered() or _phase_frame > 180:
				_check("CMD_RECOVERED_PITCH", _recovered(), "pitch=%.2f roll=%.2f vy=%.2f frames=%d" % [
					_pitch_angle(), _roll_angle(), _body.linear_velocity.y, _phase_frame])
				_next("yaw")
		"yaw":
			Input.action_press("yaw_right")
			var m: MH6AdapterTypes.CommandMapping = _produce()
			_yaw_cmd = m.command.rotation.y
			if _phase_frame == 1:
				_yaw_rate_before = _body.angular_velocity.y
			if _phase_frame == 45:
				_after_yaw()
				_next("release2")
		"release2":
			if _phase_frame == 1:
				Input.action_release("yaw_right")
			_produce()
			if _phase_frame >= 20:
				_next("recover2")
		"recover2":
			_produce()
			if _recovered() or _phase_frame > 180:
				_check("CMD_RECOVERED_YAW", _recovered(), "pitch=%.2f roll=%.2f vy=%.2f frames=%d" % [
					_pitch_angle(), _roll_angle(), _body.linear_velocity.y, _phase_frame])
				_next("roll")
		"roll":
			Input.action_press("roll_right")
			var m: MH6AdapterTypes.CommandMapping = _produce()
			_roll_cmd = m.command.rotation.z
			if _phase_frame == 1:
				_roll_before = _roll_angle()
			if _phase_frame == 45:
				_after_roll()
				_next("release3")
		"release3":
			if _phase_frame == 1:
				Input.action_release("roll_right")
			_produce()
			if _phase_frame >= 20:
				_next("mouse")
		"mouse":
			if _phase_frame == 1:
				_send_key(KEY_M)
			var m: MH6AdapterTypes.CommandMapping = _produce()
			# The adapter samples the controller's published state, which the
			# controller refreshes on its own _physics_process. Depending on node
			# order the change may surface one frame later, so collect it over a
			# short window instead of demanding it on the exact key frame.
			if _phase_frame <= 4 and m.command.mode_request != &"":
				_mouse_request = m.command.mode_request
			if _phase_frame == 8:
				_check("CMD_MOUSE_REQUEST", _mouse_request == &"mouse_flight",
					"mode_request=%s (must name the target, not the category)" % _mouse_request)
				_after_mouse(m)
				_next("keyboard_back")
		"keyboard_back":
			if _phase_frame == 1:
				_send_key(KEY_M)
			var m: MH6AdapterTypes.CommandMapping = _produce()
			if _phase_frame <= 4 and m.command.mode_request != &"":
				_keyboard_request = m.command.mode_request
			if _phase_frame == 8:
				_check("CMD_KEYBOARD_REQUEST", _keyboard_request == &"keyboard_flight",
					"mode_request=%s" % _keyboard_request)
				_after_back(m)
				_next("idle")
		"idle":
			var m: MH6AdapterTypes.CommandMapping = _produce()
			if _phase_frame == 6:
				_after_idle(m)
				_next("collective")
		"collective":
			# Phase 2A.1 P1-1: a collective-only frame is real input that the
			# generic contract cannot express. It must NOT be reported as IDLE.
			if _phase_frame == 1:
				Input.action_press("collective_up")
			var m: MH6AdapterTypes.CommandMapping = _produce()
			if _phase_frame == 10:
				_after_collective(m)
				Input.action_release("collective_up")
				_next("mode_requests")
		"mode_requests":
			_after_mode_requests()
			_done()
			return true
	return false


func _test_pure_signs() -> void:
	# MH-6 keyboard intent convention (verified in the live chain):
	#   cyclic_pitch_intent = get_axis(pitch_back, pitch_fwd) -> + = nose DOWN
	#   cyclic_roll_intent  = get_axis(roll_left, roll_right) -> + = roll RIGHT
	#   yaw_pedal_intent    = get_axis(yaw_left,  yaw_right)  -> + = nose RIGHT
	# Contract: rotation.x + = nose UP, y + = nose right, z + = right roll.
	var nose_down: Vector3 = MH6CommandAdapter.rotation_from_keyboard(1.0, 0.0, 0.0)
	_check("CMD_SIGN_PITCH", nose_down.x < 0.0 and absf(nose_down.x + 1.0) < 1e-6,
		"nose_down_intent(1.0) -> rotation.x=%.3f (must be -1: nose up is +)" % nose_down.x)
	var nose_up: Vector3 = MH6CommandAdapter.rotation_from_keyboard(-1.0, 0.0, 0.0)
	_check("CMD_SIGN_PITCH_REVERSE", nose_up.x > 0.0 and absf(nose_up.x - 1.0) < 1e-6,
		"nose_up_intent(-1.0) -> rotation.x=%.3f" % nose_up.x)
	var yaw_right: Vector3 = MH6CommandAdapter.rotation_from_keyboard(0.0, 0.0, 1.0)
	_check("CMD_SIGN_YAW", yaw_right.y > 0.0 and absf(yaw_right.y - 1.0) < 1e-6,
		"yaw_right_intent(1.0) -> rotation.y=%.3f" % yaw_right.y)
	var roll_right: Vector3 = MH6CommandAdapter.rotation_from_keyboard(0.0, 1.0, 0.0)
	_check("CMD_SIGN_ROLL", roll_right.z > 0.0 and absf(roll_right.z - 1.0) < 1e-6,
		"roll_right_intent(1.0) -> rotation.z=%.3f" % roll_right.z)
	var clamped: Vector3 = MH6CommandAdapter.rotation_from_keyboard(3.0, -5.0, 9.0)
	_check("CMD_SIGN_CLAMP", absf(clamped.x) <= 1.0 and absf(clamped.y) <= 1.0 and absf(clamped.z) <= 1.0,
		"got=(%.2f, %.2f, %.2f)" % [clamped.x, clamped.y, clamped.z])


func _bind_live() -> bool:
	_body = _level.get_node_or_null("MMTHeliBody") as MMTHeliBody
	_ctrl = _level.get_node_or_null("MMTHeliPlayerController") as MMTHeliPlayerController
	if _body == null or _ctrl == null:
		_fail("CMD_LEVEL", "missing body or controller")
		_done()
		return false
	_adapter = MH6CommandAdapter.new()
	var ok: bool = _adapter.bind(_ctrl, _body.input_mixer)
	_check("CMD_BIND", ok, "controller=%s mixer=%s" % [
		"yes" if _ctrl != null else "no", "yes" if _body.input_mixer != null else "no"])
	return ok


func _boot_aircraft() -> void:
	_body.global_transform = Transform3D(Basis.IDENTITY, Vector3(10.56204, START_ALT, 16.764647))
	_body.linear_velocity = Vector3.ZERO
	_body.angular_velocity = Vector3.ZERO
	_body.gravity_scale = 1.0
	_body.can_sleep = false
	_body.sleeping = false
	var ts: MMTTurboshaftComponent = _body.turboshaft
	ts.request_start()
	ts.run_state = 2
	ts.current_rpm = ts.target_rpm
	_body.input_mixer.assist_policy = 0
	_body.input_mixer.mouse_uses_direct_collective = false
	var alt: MMTCFSAltitudeController = _body.input_mixer.altitude
	alt.target_alt = START_ALT
	_spin_rotor(_body.main_rotor)
	_spin_rotor(_body.tail_rotor)
	if _ctrl.control_scheme != MMTHeliInputState.Scheme.KEYBOARD:
		_send_key(KEY_M)


func _spin_rotor(rotor: MMTRotorComponent) -> void:
	rotor.rotor_rpm = rotor.reference_hover_rpm
	rotor.spin_vel = rotor.reference_hover_rpm / 9.5493 * rotor.spin_direction


func _settled() -> bool:
	var alt: MMTCFSAltitudeController = _body.input_mixer.altitude
	return alt.mode == MMTCFSAltitudeController.AltMode.ALT_HOLD \
		and absf(_body.linear_velocity.y) < 0.3 \
		and absf(_body.global_position.y - START_ALT) < 3.0 \
		and _body.main_rotor.rotor_rpm > 0.9 * _body.main_rotor.reference_hover_rpm \
		and _phase_frame > 60


func _produce() -> MH6AdapterTypes.CommandMapping:
	var m: MH6AdapterTypes.CommandMapping = _adapter.produce(_frame)
	if m.outcome == MH6AdapterTypes.Outcome.MAPPED:
		_outcome_mapped += 1
	elif m.outcome == MH6AdapterTypes.Outcome.IDLE:
		_outcome_idle += 1
	return m


func _pitch_angle() -> float:
	var b: Basis = _body.global_transform.basis
	return rad_to_deg(asin(clampf(-b.z.y, -1.0, 1.0)))


func _roll_angle() -> float:
	var b: Basis = _body.global_transform.basis
	return rad_to_deg(asin(clampf(b.x.y, -1.0, 1.0)))


func _after_pitch() -> void:
	var now: float = _pitch_angle()
	_check("CMD_LIVE_PITCH_SIGN", _pitch_cmd < -0.9,
		"command.rotation.x=%.3f (nose-down intent must be negative)" % _pitch_cmd)
	_check("CMD_LIVE_PITCH_RESPONSE", now < _pitch_before - 2.0,
		"pitch %.2f -> %.2f deg (airframe nosed down when rotation.x < 0)" % [_pitch_before, now])


func _recovered() -> bool:
	return absf(_pitch_angle()) <= 6.0 and absf(_roll_angle()) <= 6.0 \
		and absf(_body.linear_velocity.y) < 1.5


func _after_yaw() -> void:
	# Godot is right-handed with +Y up, so a POSITIVE angular velocity around +Y
	# turns the nose to the LEFT (counter-clockwise seen from above). The contract
	# says rotation.y + means "nose right", therefore a correct response is a
	# NEGATIVE yaw rate - the command sign and the body rate sign are opposite by
	# construction, not by accident.
	var now_rate: float = _body.angular_velocity.y
	_check("CMD_LIVE_YAW_SIGN", _yaw_cmd > 0.9,
		"command.rotation.y=%.3f (nose-right intent must be positive)" % _yaw_cmd)
	_check("CMD_LIVE_YAW_RESPONSE", now_rate < _yaw_rate_before - 0.05,
		"angular_velocity.y %.3f -> %.3f rad/s (negative = clockwise from above = nose right)" % [
			_yaw_rate_before, now_rate])


func _after_roll() -> void:
	var now: float = _roll_angle()
	_check("CMD_LIVE_ROLL_SIGN", _roll_cmd > 0.9,
		"command.rotation.z=%.3f (right-roll intent must be positive)" % _roll_cmd)
	_check("CMD_LIVE_ROLL_RESPONSE", now < _roll_before - 2.0,
		"roll %.2f -> %.2f deg (right wing down = negative roll angle)" % [_roll_before, now])


func _after_mouse(m: MH6AdapterTypes.CommandMapping) -> void:
	_check("CMD_MOUSE_SCHEME", _ctrl.control_scheme == MMTHeliInputState.Scheme.MOUSE,
		"scheme=%d" % _ctrl.control_scheme)
	_check("CMD_MOUSE_ROTATION_GAP",
		m.rotation_status == MH6AdapterTypes.FieldStatus.SEMANTIC_GAP
			and m.command.rotation.is_zero_approx(),
		"rotation_status=%s rotation=(%.2f, %.2f, %.2f)" % [
			MH6AdapterTypes.status_name(m.rotation_status),
			m.command.rotation.x, m.command.rotation.y, m.command.rotation.z])
	_check("CMD_MOUSE_TRANSLATION_GAP",
		m.translation_status == MH6AdapterTypes.FieldStatus.SEMANTIC_GAP,
		"translation_status=%s" % MH6AdapterTypes.status_name(m.translation_status))
	_check("CMD_MOUSE_PRECISION",
		m.precision_status == MH6AdapterTypes.FieldStatus.AVAILABLE
			and m.command.precision > 0.05,
		"precision=%.2f status=%s" % [
			m.command.precision, MH6AdapterTypes.status_name(m.precision_status)])
	_check("CMD_MOUSE_OUTCOME",
		m.outcome == MH6AdapterTypes.Outcome.UNSUPPORTED and not m.command.is_valid,
		"outcome=%s valid=%s reason=%s" % [
			MH6AdapterTypes.outcome_name(m.outcome), str(m.command.is_valid), m.reason])
	_check("CMD_MOUSE_NOT_FAKED", m.command.rotation.is_zero_approx(),
		"absolute target attitude was NOT squeezed into normalised axes")


func _after_back(m: MH6AdapterTypes.CommandMapping) -> void:
	_check("CMD_BACK_SCHEME", _ctrl.control_scheme == MMTHeliInputState.Scheme.KEYBOARD,
		"scheme=%d" % _ctrl.control_scheme)
	_check("CMD_BACK_ROTATION_AVAILABLE",
		m.rotation_status == MH6AdapterTypes.FieldStatus.AVAILABLE,
		"rotation_status=%s" % MH6AdapterTypes.status_name(m.rotation_status))


func _after_idle(m: MH6AdapterTypes.CommandMapping) -> void:
	_check("CMD_IDLE_OUTCOME", m.outcome == MH6AdapterTypes.Outcome.IDLE,
		"outcome=%s valid=%s reason=%s" % [
			MH6AdapterTypes.outcome_name(m.outcome), str(m.command.is_valid), m.reason])
	_check("CMD_IDLE_NOT_VALID", not m.command.is_valid,
		"a centred stick must not be reported as a valid command")
	_check("CMD_OUTCOME_MIX", _outcome_mapped > 0 and _outcome_idle > 0,
		"mapped_frames=%d idle_frames=%d" % [_outcome_mapped, _outcome_idle])
	_check("CMD_TRANSLATION_ALWAYS_GAP",
		m.translation_status == MH6AdapterTypes.FieldStatus.SEMANTIC_GAP,
		"collective is not a translation intent (status=%s)" % MH6AdapterTypes.status_name(m.translation_status))


func _after_collective(m: MH6AdapterTypes.CommandMapping) -> void:
	_check("CMD_COLLECTIVE_UNSUPPORTED",
		m.outcome == MH6AdapterTypes.Outcome.UNSUPPORTED and not m.command.is_valid,
		"outcome=%s valid=%s collective=%.2f reason=%s" % [
			MH6AdapterTypes.outcome_name(m.outcome), str(m.command.is_valid),
			m.source_collective_intent, m.reason])
	_check("CMD_COLLECTIVE_NOT_IDLE", m.outcome != MH6AdapterTypes.Outcome.IDLE,
		"a held collective is pilot input, not an idle frame")
	_check("CMD_COLLECTIVE_NOT_TRANSLATED",
		m.command.translation.is_zero_approx(),
		"collective was NOT squeezed into translation.y: (%.2f, %.2f, %.2f)" % [
			m.command.translation.x, m.command.translation.y, m.command.translation.z])


## Phase 2A.1 P1-2: every selector change must name the target it selected, and
## two changes on one frame must both survive (one in mode_request, the rest in
## extra_requests) instead of the later one overwriting the earlier.
func _after_mode_requests() -> void:
	var mixer: MMTHeliInputFilterComponent = _body.input_mixer

	mixer.assist_policy = 2
	var hover: MH6AdapterTypes.CommandMapping = _produce()
	_check("CMD_REQ_HOVER_TARGET", hover.command.mode_request == &"hover_assist",
		"mode_request=%s (assist_policy=2)" % hover.command.mode_request)
	_check("CMD_REQ_STATUS_DERIVED",
		hover.mode_request_status == MH6AdapterTypes.FieldStatus.DERIVED,
		"status=%s" % MH6AdapterTypes.status_name(hover.mode_request_status))

	var quiet: MH6AdapterTypes.CommandMapping = _produce()
	_check("CMD_REQ_QUIET_NEXT_FRAME", quiet.command.mode_request == &"",
		"mode_request=%s (no selector moved this frame)" % quiet.command.mode_request)

	mixer.assist_policy = 3
	var cruise: MH6AdapterTypes.CommandMapping = _produce()
	_check("CMD_REQ_CRUISE_TARGET", cruise.command.mode_request == &"cruise",
		"mode_request=%s (assist_policy=3)" % cruise.command.mode_request)

	# Mouse flight V key: the same collective source, a different selector.
	var before: bool = mixer.mouse_uses_direct_collective
	mixer.mouse_uses_direct_collective = not before
	var flipped: MH6AdapterTypes.CommandMapping = _produce()
	var want: StringName = &"direct_collective" if not before else &"managed_collective"
	_check("CMD_REQ_MOUSE_DIRECT_TRACKED", flipped.command.mode_request == want,
		"mouse_uses_direct_collective %s -> %s, mode_request=%s" % [
			str(before), str(not before), flipped.command.mode_request])

	# Two selectors on the SAME frame: policy wins the single slot, the second
	# request must still be recorded.
	mixer.assist_policy = 4
	mixer.vertical_mode = 0
	var dual: MH6AdapterTypes.CommandMapping = _produce()
	_check("CMD_REQ_DUAL_PRIMARY", dual.command.mode_request == &"manual",
		"mode_request=%s" % dual.command.mode_request)
	_check("CMD_REQ_DUAL_SECONDARY", dual.extra_requests.has(&"direct_collective"),
		"extra_requests=%s" % str(dual.extra_requests))
	_check("CMD_REQ_DUAL_IN_REASON", dual.reason.contains("also:"),
		"reason=%s" % dual.reason)

	mixer.assist_policy = 0
	mixer.vertical_mode = 1
	var restored: MH6AdapterTypes.CommandMapping = _produce()
	_check("CMD_REQ_RESTORED",
		restored.command.mode_request == &"policy.auto" \
			and restored.extra_requests.has(&"managed_collective"),
		"mode_request=%s extra=%s" % [restored.command.mode_request, str(restored.extra_requests)])


func _send_key(keycode: Key) -> void:
	var ev := InputEventKey.new()
	ev.keycode = keycode
	ev.physical_keycode = keycode
	ev.pressed = true
	ev.echo = false
	_ctrl._input(ev)


func _next(phase: String) -> void:
	_phase = phase
	_phase_frame = 0


func _check(name: String, condition: bool, detail: String) -> void:
	_checks += 1
	if condition:
		print("COMMAND %s %s -> PASS" % [name, detail])
	else:
		_fails += 1
		print("COMMAND %s %s -> FAIL" % [name, detail])


func _fail(name: String, detail: String) -> void:
	_checks += 1
	_fails += 1
	print("COMMAND %s %s -> FAIL" % [name, detail])


func _done() -> void:
	for action: String in ["pitch_fwd", "pitch_back", "roll_left", "roll_right",
			"yaw_left", "yaw_right", "collective_up", "collective_down"]:
		if Input.is_action_pressed(action):
			Input.action_release(action)
	print("COMMAND SUMMARY checks=%d fails=%d" % [_checks, _fails])
	print("VERIFY_COMMAND_MAPPING DONE fails=%d" % _fails)
	quit(0 if _fails == 0 else 1)
