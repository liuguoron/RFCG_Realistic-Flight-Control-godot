extends SceneTree
## 配置快照断言：出厂场景里"看不见的默认值"必须与文档登记的一致。
##
## 背景：`@export` 新增后如果没人把它序列化进场景，实际运行值就是代码里的默认值，
## 编辑器里看不到、文档里也无法核对。这类"静默默认值"已经导致过两次误判
## （平移升力 ETL、鼠标俯仰速率模式），所以把关键开关固化成断言。
##
## 用法：-s res://tests/fcs/verify_config.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"

var _fails := 0
var _checks := 0

func _check(name: String, ok: bool, detail: String) -> void:
	_checks += 1
	if not ok:
		_fails += 1
	print("%s %s -> %s" % [name, detail, "PASS" if ok else "FAIL"])

func _physics_process(_delta: float) -> bool:
	if Engine.get_physics_frames() < 2:
		return false
	var lvl: Node = (load(LEVEL) as PackedScene).instantiate()
	root.add_child(lvl)
	var heli: Node = lvl.get_node("MMTHeliBody")
	var filt: Node = heli.get_node("MMT_Physics_Nodes/Drivetrain/InputFilter")
	var ctrl: Node = lvl.get_node("MMTHeliPlayerController")
	var rotor: Node = heli.get_node("MMT_Physics_Nodes/Rotors/MainRotor")

	# 平移升力 ETL：HANDOFF §2 写"默认开"，实际由 vehicle/mh6_little_bird.tscn
	# 的 MainRotor 覆盖。断言运行期确实为 true，文档才算可信。
	var etl := bool(rotor.get("translational_lift_enabled"))
	_check("CFG_ETL_ENABLED", etl, "translational_lift_enabled=%s (HANDOFF 声称默认开)" % etl)

	# 鼠标俯仰控制架构：true = 速率路径（单边渐近限幅），false = 目标姿态路径。
	var rate_mode := bool(filt.get("mouse_pitch_rate_mode"))
	_check("CFG_PITCH_RATE_MODE", rate_mode, "mouse_pitch_rate_mode=%s" % rate_mode)

	# 飞控真实俯仰门限 = min(max_thrust_tilt_deg, mouse_pitch_rate_limit_deg)。
	var tilt := float(filt.get("max_thrust_tilt_deg"))
	var rate_lim := float(filt.get("mouse_pitch_rate_limit_deg"))
	var gate := rad_to_deg(float(filt.call("mouse_pitch_gate_rad")))
	_check("CFG_PITCH_GATE", is_equal_approx(gate, 25.0),
		"gate=%.2f deg (tilt=%.1f rate_limit=%.1f)" % [gate, tilt, rate_lim])

	# 接近门限时的渐近段长度：越大越早开始减速，反向手感越"软"。
	var taper := float(filt.get("mouse_pitch_limit_taper_deg"))
	_check("CFG_PITCH_TAPER", is_equal_approx(taper, 6.0), "taper=%.2f deg" % taper)

	# 鼠标方案的手感参数（关卡覆盖值）。
	var yaw_s := float(ctrl.get("mouse_yaw_sensitivity"))
	var pitch_s := float(ctrl.get("mouse_pitch_sensitivity"))
	var bank := float(ctrl.get("mouse_max_bank_deg"))
	_check("CFG_MOUSE_SENS", is_equal_approx(yaw_s, 8.0) and is_equal_approx(pitch_s, 3.0) and is_equal_approx(bank, 30.0),
		"yaw=%.1f pitch=%.1f bank=%.1f" % [yaw_s, pitch_s, bank])

	# 目标角上限必须等于飞控门限，否则又会积累"隐形蓄水池"。
	var target_limit := float(ctrl.get("mouse_pitch_limit_deg"))
	_check("CFG_TARGET_LIMIT_ALIGNED", target_limit >= gate,
		"controller=%.1f deg, FCS gate=%.2f deg（前者被 _pitch_gate_deg 覆盖，仅作兜底）" % [target_limit, gate])

	# 上面读到的值有可能只是代码默认值——必须确认场景文件里真的写了这几行，
	# 否则编辑器里看不到、也改不动，正是"静默默认值"的来源。
	var base := FileAccess.get_file_as_string("res://vehicle/mh6_little_bird.tscn")
	var want := ["translational_lift_enabled = true", "mouse_pitch_rate_mode = true", "mouse_pitch_limit_taper_deg = 6.0"]
	var missing := PackedStringArray()
	for line in want:
		if not base.contains(line):
			missing.append(line)
	_check("CFG_SERIALIZED_IN_SCENE", missing.is_empty(),
		"explicit=%d/%d missing=%s" % [want.size() - missing.size(), want.size(), str(missing)])

	print("CFG_SUMMARY pass=%d fail=%d" % [_checks - _fails, _fails])
	print("VERIFY_CONFIG DONE")
	return true
