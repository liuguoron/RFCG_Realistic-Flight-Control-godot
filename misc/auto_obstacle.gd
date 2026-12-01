@tool
extends NavigationObstacle3D
class_name RuntimeObstacle

@export var size: Vector3 = Vector3(4, 3, 4)
@export var extra_margin: float = 0.3
@export var bake_delay: float = 0.2          # 延迟一点更稳
@export var debug_draw: bool = true

func _ready() -> void:
	height = size.y + 1.2
	affect_navigation_mesh = true
	carve_navigation_mesh = true      # 一开始就挖洞
	avoidance_enabled = true
	
	_create_vertices()
	
	# 延迟一小会儿再 bake（重要！避免 ready 阶段 bake 失败）
	var timer = Timer.new()
	timer.wait_time = bake_delay
	timer.one_shot = true
	timer.timeout.connect(_bake_now)
	add_child(timer)
	timer.start()

	print("RuntimeObstacle 测试版已创建 | 位置: ", global_position, " | Size: ", size)


func _create_vertices() -> void:
	var half = (size * 0.5) + Vector3(extra_margin, 0, extra_margin)
	vertices = PackedVector3Array([
		Vector3(-half.x, 0, -half.z),
		Vector3( half.x, 0, -half.z),
		Vector3( half.x, 0,  half.z),
		Vector3(-half.x, 0,  half.z)
	])


func _bake_now() -> void:
	var nav_region = _find_navigation_region()
	if nav_region:
		print("RuntimeObstacle: 正在 carve + bake 导航网格...")
		nav_region.bake_navigation_mesh(true)   # true = 后台线程，不卡帧
	else:
		push_warning("RuntimeObstacle: 未能找到 NavigationRegion3D")


func _find_navigation_region() -> NavigationRegion3D:
	var root = get_tree().current_scene
	return _recursive_find(root) as NavigationRegion3D


func _recursive_find(node: Node) -> Node:
	if node is NavigationRegion3D:
		return node
	for child in node.get_children():
		var found = _recursive_find(child)
		if found:
			return found
	return null


# ==================== Debug 可视化（修复版） ====================

func _process(_delta: float) -> void:
	if not debug_draw or not is_inside_tree():
		return

	# 1. 修正高度：必须包含你 _ready 里加的那 1.2！
	var actual_height = size.y + 1.2
	
	# 2. 修正中心点：使用节点的局部 Y 轴 (global_transform.basis.y) 向上偏移
	# 这样即使模型旋转或倾斜，盒子也不会错位
	var center = global_position + (global_transform.basis.y * actual_height * 0.5)

	# 3. 修正尺寸：把真实的 actual_height 传进去
	var draw_size = Vector3(
		size.x + (extra_margin * 2), 
		actual_height, 
		size.z + (extra_margin * 2)
	)
	
	# 4. 获取节点真实的旋转，而不是写死 IDENTITY
	var real_rotation = global_transform.basis.get_rotation_quaternion()

	# ==================== 绘制调用 ====================
	# 修正 API 传参：显式传入 true 确保两个框都是【居中】绘制的
	
	# 1. 半透明青色（如果要表示范围）
	# 注意：如果你用的是 godot-debug-draw-3d，纯 draw_box 只画线框。
	# 想画实心需要查阅该插件是否提供 draw_box_solid 或类似方法，这里统一修正为居中线框
	DebugDraw3D.draw_box(center, real_rotation, draw_size, Color(0.0, 0.75, 1.0, 0.5), true)

	# 2. 亮黄色清晰边框 
	# (把原本错当成厚度的 0.12 删掉，改为显式的 true 让它居中)
	# 如果你的插件支持线宽，通常是通过 DebugDraw3D.config 之类的全局配置改，而不是直接传参
	DebugDraw3D.draw_box(center, real_rotation, draw_size, Color.YELLOW, true)

	# 3. 白色文字（挂在实际高度的最顶端上方 0.5 米处）
	var text_pos = center + (global_transform.basis.y * (actual_height * 0.5 + 0.5))
	DebugDraw3D.draw_text(text_pos, "OBSTACLE\nSize: " + str(size), 24, Color.WHITE)
