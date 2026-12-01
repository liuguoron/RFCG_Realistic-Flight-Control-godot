# res://vehicle/visuals/mmt_rotor_visual.gd
extends Node3D
class_name MMTRotorVisualComponent

# Handles the visual representation of a physics-driven rotor,
# including rotation, cyclic tilt, and a motion blur effect.

@export_category("Physics Binding")
# The physics rotor component this visual is bound to (source of truth).
## 跟随其转速与倾斜的旋翼组件。
@export var target_rotor: MMTRotorComponent

@export_category("Visual Settings")
enum SpinAxis { X, Y, Z }
# The local axis of rotation (usually Y for main rotors, X for tail rotors).
## 桨叶绕哪个自身轴旋转（与模型桨毂一致）。
@export var spin_axis: SpinAxis = SpinAxis.Y

# Visual spin direction compensation: -1.0 reverses the visual rotation only.
# Use when the rotor mesh disc was flipped to face the other side, so the blades
# would otherwise appear to sweep against their pitch. Physics is NOT affected.
## 模型朝向相反时设为 -1，使桨叶转向正确。
@export var visual_spin_sign: float = 1.0

# If true, applies cyclic tilt to the rotor disc based on the physics component's state.
## 是否让桨盘跟着周期变距倾斜。
@export var apply_cyclic_tilt: bool = true
# Multiplier for the visual tilt effect. Can be > 1.0 to exaggerate the motion for clarity.
## 视觉倾斜放大倍数（只影响外观）。
@export var tilt_visual_multiplier: float = 1.2

@export_category("Rotor Blur (Optional)")
# The mesh for the rotor when it's static or spinning slowly.
## 低转速时显示的实体桨叶网格。
@export var solid_mesh: MeshInstance3D
# The mesh used to simulate motion blur at high RPMs.
## 高转速时替换的模糊桨盘网格（可选）。
@export var blurred_mesh: MeshInstance3D
# The RPM at which the rotor starts to transition to the blurred mesh.
## 超过该转速改用模糊网格。
@export var blur_rpm_threshold: float = 150.0

var _current_angle: float = 0.0
var _local_spin_vector: Vector3

func _ready() -> void:
	match spin_axis:
		SpinAxis.X: _local_spin_vector = Vector3.RIGHT
		SpinAxis.Y: _local_spin_vector = Vector3.UP
		SpinAxis.Z: _local_spin_vector = Vector3.BACK

func _process(delta: float) -> void:
	if not target_rotor:
		return

	# 1. Integrate Rotation Angle
	# We integrate the angle in _process for the smoothest possible visual rotation,
	# independent of the physics tick rate.
	# target_rotor.spin_vel is angular velocity in rad/s.
	_current_angle = wrapf(_current_angle + target_rotor.spin_vel * visual_spin_sign * delta, 0.0, TAU)
	
	var spin_basis = Basis(_local_spin_vector, _current_angle)

	# 2. Apply Cyclic Tilt
	var tilt_basis = Basis()
	if apply_cyclic_tilt and target_rotor.rotor_type == MMTRotorComponent.RotorType.MAIN:
		# In Godot's right-hand coordinate system (+X Right, +Y Up, +Z Back):
		# A positive physics tilt_x (pitch) means lift tilts forward (towards -Z).
		# To tilt the visual disc forward, we must rotate negatively around the X-axis.
		var pitch_visual = -target_rotor._actual_tilt_x * tilt_visual_multiplier
		
		# A positive physics tilt_z (roll) means lift tilts right (towards +X).
		# To tilt the visual disc right, we must rotate negatively around the Z-axis.
		var roll_visual  = -target_rotor._actual_tilt_z * tilt_visual_multiplier
		
		tilt_basis = Basis.from_euler(Vector3(pitch_visual, 0.0, roll_visual))

	# 3. Combine and Apply Transforms
	# The order matters: first apply the local spin, then tilt the entire rotated plane.
	transform.basis = tilt_basis * spin_basis

	# 4. Handle Rotor Blur
	if solid_mesh and blurred_mesh:
		var rpm = target_rotor.rotor_rpm
		# Calculate a 0.0-1.0 alpha for a smooth transition.
		var blur_alpha = clampf((rpm - blur_rpm_threshold) / 100.0, 0.0, 1.0)
		
		# Toggle visibility to save render performance.
		solid_mesh.visible = blur_alpha < 1.0
		blurred_mesh.visible = blur_alpha > 0.0
		
		# If the blurred mesh material supports transparency, fade it in.
		if blurred_mesh.visible and blurred_mesh.get_active_material(0):
			var mat = blurred_mesh.get_active_material(0) as StandardMaterial3D
			if mat:
				mat.albedo_color.a = blur_alpha
