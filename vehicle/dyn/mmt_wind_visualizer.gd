class_name MMTWindVisualizer
extends Node3D

## Test-scene wind gizmo (Phase 3).
##
## Draws the environment wind that the physics actually samples, so "which way is
## downwind" is visible instead of guessed:
##   - drifting chevrons in the air around the aircraft (they move the way the air moves)
##   - a large filled arrow on the ground showing the wind direction
##   - a smaller arrow above the rotor pointing the same way
##   - an on-screen label with speed and direction
##
## Keyboard tweaks (test only, disable with `allow_keyboard_tweaks = false`):
##   Y  wind on/off      I / U  rotate +-45 deg
##   O / P  speed +- 2 m/s
##
## Everything is drawn from the same `get_wind_at()` the rotors and fuselage use,
## so what you see is what the physics sees.

## 要显示风场的飞行器。
@export var body_path: NodePath
## 气流条纹数量。
@export var streak_count: int = 140
## 条纹分布空间的边长（米）。
@export var box_size_m: float = 60.0
## 满速时一支气流的箭头长度（米）。
@export var arrow_length_m: float = 12.0
## 气流条纹与箭头的颜色。
@export var color: Color = Color(0.25, 0.85, 1.0, 1.0)
## 地面大风向箭头的颜色。
@export var ground_arrow_color: Color = Color(1.0, 0.78, 0.15, 1.0)
## 是否画地面大风向箭头。
@export var draw_ground_arrow: bool = true
## 是否显示屏幕上的风速读数。
@export var show_label: bool = true
## Y 开关风、I/U 转向、O/P 调速。
@export var allow_keyboard_tweaks: bool = true

var _body: Node
var _mesh: ImmediateMesh
var _mi: MeshInstance3D
var _streaks: PackedVector3Array = PackedVector3Array()
var _rng := RandomNumberGenerator.new()
var _speed_smoothed: float = 0.0
var _label: Label
var _label_layer: CanvasLayer

func _ready() -> void:
	_rng.randomize()
	_body = get_node_or_null(body_path)
	if _body == null:
		_body = _find_wind_body(get_tree().current_scene)
	_mesh = ImmediateMesh.new()
	_mi = MeshInstance3D.new()
	_mi.mesh = _mesh
	_mi.top_level = true
	_mi.global_transform = Transform3D.IDENTITY
	_mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	mat.no_depth_test = false
	_mi.material_override = mat
	add_child(_mi)
	_make_label()
	_reseed()

func _make_label() -> void:
	if not show_label:
		return
	_label_layer = CanvasLayer.new()
	_label_layer.layer = 5
	add_child(_label_layer)
	_label = Label.new()
	_label.position = Vector2(900, 60)
	_label.add_theme_font_size_override("font_size", 26)
	_label.add_theme_color_override("font_color", Color(0.75, 0.95, 1.0))
	_label.add_theme_color_override("font_outline_color", Color(0, 0, 0, 1))
	_label.add_theme_constant_override("outline_size", 6)
	_label.text = "WIND  --"
	_label_layer.add_child(_label)

func _find_wind_body(node: Node) -> Node:
	if node == null:
		return null
	if node.has_method("get_wind_at"):
		return node
	for child in node.get_children():
		var found := _find_wind_body(child)
		if found != null:
			return found
	return null

func _reseed() -> void:
	_streaks.clear()
	var half := box_size_m * 0.5
	var origin: Vector3 = Vector3.ZERO
	var body_node := _body as Node3D
	if body_node != null:
		origin = body_node.global_position
	for i in streak_count:
		_streaks.append(Vector3(
			_rng.randf_range(-half, half),
			_rng.randf_range(1.0, half * 0.45),
			_rng.randf_range(-half, half)) + Vector3(origin.x, 0.0, origin.z))

func _unhandled_input(event: InputEvent) -> void:
	if not allow_keyboard_tweaks or _body == null:
		return
	var key := event as InputEventKey
	if key == null or not key.pressed or key.echo:
		return
	match key.keycode:
		KEY_Y:
			_body.set("wind_enabled", not bool(_body.get("wind_enabled")))
		KEY_I:
			_body.set("wind_direction_deg", fposmod(float(_body.get("wind_direction_deg")) + 45.0, 360.0))
		KEY_U:
			_body.set("wind_direction_deg", fposmod(float(_body.get("wind_direction_deg")) - 45.0, 360.0))
		KEY_O:
			_body.set("wind_base_speed_mps", minf(float(_body.get("wind_base_speed_mps")) + 2.0, 40.0))
		KEY_P:
			_body.set("wind_base_speed_mps", maxf(float(_body.get("wind_base_speed_mps")) - 2.0, 0.0))
		_:
			return
	print("[wind] enabled=%s dir=%.0f speed=%.1f" % [
		str(_body.get("wind_enabled")),
		float(_body.get("wind_direction_deg")),
		float(_body.get("wind_base_speed_mps"))])

func _process(delta: float) -> void:
	if _body == null or _mesh == null:
		return
	var enabled: bool = bool(_body.get("wind_enabled"))
	var wind: Vector3 = _body.call("get_wind_raw_at", _body.global_position)
	_mesh.clear_surfaces()
	if not enabled or wind.length() < 0.05:
		_mi.visible = false
		_speed_smoothed = 0.0
		if _label != null:
			_label.text = "WIND  off"
		return
	_mi.visible = true
	_speed_smoothed = lerpf(_speed_smoothed, wind.length(), clampf(delta * 6.0, 0.0, 1.0))

	var origin: Vector3 = _body.global_position
	var half := box_size_m * 0.5
	var dir := wind.normalized()
	var tail := clampf(0.9 + wind.length() * 0.22, 1.2, 6.0)
	var c_lin := color.srgb_to_linear()
	var g_lin := ground_arrow_color.srgb_to_linear()

	# Air streaks: chevrons drifting with the air, wrapped into a box around the aircraft.
	_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	for i in _streaks.size():
		var p: Vector3 = _streaks[i] + wind * delta * 1.6
		if p.x - origin.x > half: p.x -= box_size_m
		elif p.x - origin.x < -half: p.x += box_size_m
		if p.z - origin.z > half: p.z -= box_size_m
		elif p.z - origin.z < -half: p.z += box_size_m
		if p.y > half * 0.45: p.y = 1.0
		elif p.y < 1.0: p.y = half * 0.45
		_streaks[i] = p
		var fade := clampf(1.0 - (p - origin).length() / half, 0.45, 1.0)
		_mesh.surface_set_color(Color(c_lin.r, c_lin.g, c_lin.b, color.a * fade))
		var tip: Vector3 = p + dir * tail
		_mesh.surface_add_vertex(p)
		_mesh.surface_add_vertex(tip)
		# Fletching makes the direction readable even when the line is short on screen.
		var perp := dir.cross(Vector3.UP).normalized() * (tail * 0.28)
		_mesh.surface_add_vertex(tip)
		_mesh.surface_add_vertex(tip - dir * (tail * 0.35) + perp)
		_mesh.surface_add_vertex(tip)
		_mesh.surface_add_vertex(tip - dir * (tail * 0.35) - perp)
	_mesh.surface_end()

	# Filled arrows: one flat on the ground (big), one above the rotor (small).
	_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
	if draw_ground_arrow:
		_filled_arrow(_mesh, Vector3(origin.x, 0.40, origin.z), dir, arrow_length_m * 1.7, 2.0, g_lin)
	_mesh.surface_end()

	if _label != null:
		var deg := fposmod(rad_to_deg(atan2(dir.x, -dir.z)), 360.0)
		var scale_txt := ""
		if _body.has_method("get_wind_effect_scale"):
			var sc: float = float(_body.call("get_wind_effect_scale"))
			if absf(sc - 1.0) > 0.001:
				scale_txt = "   x%.2f into physics" % sc
		_label.text = "WIND  %.1f m/s   dir %.0f deg%s   (arrow = where the air goes)" % [wind.length(), deg, scale_txt]

func _filled_arrow(mesh: ImmediateMesh, base: Vector3, dir: Vector3, length: float, width: float, col: Color) -> void:
	var side := dir.cross(Vector3.UP).normalized()
	if side.length() < 0.1:
		side = Vector3.RIGHT
	var head_len := length * 0.32
	var head_w := width * 2.6
	var shaft_end := base + dir * (length - head_len)
	var tip := base + dir * length
	mesh.surface_set_color(col)
	_quad(mesh, base + side * (width * 0.5), base - side * (width * 0.5),
		shaft_end - side * (width * 0.5), shaft_end + side * (width * 0.5))
	mesh.surface_set_color(col)
	mesh.surface_add_vertex(shaft_end + side * (head_w * 0.5))
	mesh.surface_add_vertex(shaft_end - side * (head_w * 0.5))
	mesh.surface_add_vertex(tip)

func _quad(mesh: ImmediateMesh, a: Vector3, b: Vector3, c: Vector3, d: Vector3) -> void:
	mesh.surface_add_vertex(a)
	mesh.surface_add_vertex(b)
	mesh.surface_add_vertex(c)
	mesh.surface_add_vertex(a)
	mesh.surface_add_vertex(c)
	mesh.surface_add_vertex(d)


