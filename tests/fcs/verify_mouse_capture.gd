extends SceneTree
## 鼠标捕获回归：切换控制方案时指针必须始终保持 CAPTURED。
##
## 历史缺陷：从鼠标切回键盘后指针被放出来（`_set_captured(false)`），键盘模式
## 的自由观察相机因此收不到鼠标，必须按一次 ESC 打开/关闭暂停菜单才能恢复。
## 该缺陷只能在真实窗口里验证——headless 下 Input.mouse_mode 永远是 VISIBLE，
## 所以本脚本必须在**不加 --headless** 的情况下运行。
##
## 用法：godot --fixed-fps 60 --path <proj> -s res://tests/fcs/verify_mouse_capture.gd

const LEVEL := "res://levels/mh6_little_bird_demo.tscn"

var _ctrl: Node
var _rig: Node
var _f := 0
var _fails := 0
var _mode_mouse := -1
var _mode_keyboard := -1

func _initialize() -> void:
	var lvl: Node = (load(LEVEL) as PackedScene).instantiate()
	root.add_child(lvl)
	_ctrl = lvl.get_node("MMTHeliPlayerController")
	_rig = lvl.get_node("CameraRig")

func _check(name: String, ok: bool, detail: String) -> void:
	if not ok:
		_fails += 1
	print("%s %s -> %s" % [name, detail, "PASS" if ok else "FAIL"])

func _physics_process(_delta: float) -> bool:
	_f += 1
	if _f == 5:
		# 进入鼠标模式：指针必须被捕获。
		_ctrl.set("control_scheme", 1)
		_ctrl.call("_on_scheme_changed")
		_mode_mouse = int(Input.mouse_mode)
	if _f == 12:
		_check("CAPTURE_TO_MOUSE", _mode_mouse == Input.MOUSE_MODE_CAPTURED,
			"mode=%d want=%d" % [_mode_mouse, Input.MOUSE_MODE_CAPTURED])
	if _f == 15:
		# 切回键盘：这是历史缺陷点，指针必须仍然被捕获。
		_ctrl.set("control_scheme", 0)
		_ctrl.call("_on_scheme_changed")
		_mode_keyboard = int(Input.mouse_mode)
	if _f == 22:
		_check("CAPTURE_TO_KEYBOARD", _mode_keyboard == Input.MOUSE_MODE_CAPTURED,
			"mode=%d want=%d" % [_mode_keyboard, Input.MOUSE_MODE_CAPTURED])
		var look := bool(_rig.get("user_look_enabled"))
		var follow := bool(_rig.get("heading_follow"))
		_check("CAPTURE_KEYBOARD_LOOK_ENABLED", look and not follow,
			"user_look=%s heading_follow=%s" % [look, follow])
		# 捕获状态下相机必须能受理鼠标（_input 的第一道闸门是 mouse_mode）。
		var yaw_before: float = float(_rig.call("get_yaw_deg"))
		var ev := InputEventMouseMotion.new()
		ev.relative = Vector2(50.0, 0.0)
		_rig.call("_input", ev)
		var d_yaw: float = absf(float(_rig.call("get_yaw_deg")) - yaw_before)
		_check("CAPTURE_KEYBOARD_MOUSE_DRIVES", d_yaw > 1.0, "d_yaw=%.2f deg" % d_yaw)
	if _f == 30:
		print("VERIFY_CAPTURE DONE fails=%d" % _fails)
		# 绝不给用户留下一个被锁住的指针。
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
		return true
	return false
