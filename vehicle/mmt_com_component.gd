# res://vehicle/mmt_com_component.gd
@tool
extends Marker3D
class_name MMTCoMComponent

@export var draw_gizmo: bool = true

func _process(_delta: float) -> void:
	if Engine.is_editor_hint() and draw_gizmo:
		# Draw a gizmo in the editor to represent the Center of Mass (CoM).
		if Engine.has_singleton("DebugDraw3D"):
			DebugDraw3D.draw_sphere(global_position, 0.15, Color.WEB_GRAY)
			DebugDraw3D.draw_arrow(global_position, global_position + global_transform.basis.y * 0.5, Color.GREEN, 0.1)
