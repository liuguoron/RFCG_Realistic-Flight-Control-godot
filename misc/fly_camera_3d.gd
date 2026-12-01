extends Camera3D

@export_category("Camera Movement")
@export var base_speed := 8.0
@export var sprint_multiplier := 2.5
@export var accel := 15.0
@export var mouse_sensitivity := 0.25
@export var mouse_smoothing := 18.0
@export var move_damping := 6.0

@export_category("Interaction")
# The object that will be teleported when left-clicking with mouse visible.
@export var target_object: Node3D
@export var ray_length: float = 1000.0


var velocity := Vector3.ZERO
var target_rotation := Vector3.ZERO

var current_aim_position := Vector3.ZERO
var is_aiming_at_ground := false


func _ready() -> void:
	Input.mouse_mode = Input.MOUSE_MODE_CAPTURED
	target_rotation = rotation


func _input(event: InputEvent) -> void:
	# Mouse look
	if event is InputEventMouseMotion and Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		var sens = mouse_sensitivity * 0.01
		target_rotation.y -= event.relative.x * sens
		target_rotation.x -= event.relative.y * sens
		target_rotation.x = clamp(target_rotation.x, -PI/2 + 0.01, PI/2 - 0.01)
	
	# Toggle mouse capture
	if event.is_action_pressed("ui_cancel"):
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE if Input.mouse_mode == Input.MOUSE_MODE_CAPTURED else Input.MOUSE_MODE_CAPTURED
	
	# Speed adjustment with mouse wheel
	if event is InputEventMouseButton:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			base_speed *= 1.18
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			base_speed /= 1.18
		
		# Teleport only when mouse is visible (not captured)
		if event.button_index == MOUSE_BUTTON_LEFT and event.pressed:
			if Input.mouse_mode != Input.MOUSE_MODE_CAPTURED:
				_teleport_target()


func _physics_process(_delta: float) -> void:
	_update_raycast()


func _process(delta: float) -> void:
	# Smooth camera rotation
	rotation.x = lerp_angle(rotation.x, target_rotation.x, 1.0 - exp(-mouse_smoothing * delta))
	rotation.y = lerp_angle(rotation.y, target_rotation.y, 1.0 - exp(-mouse_smoothing * delta))
	
	# Movement
	var input_dir := Vector3.ZERO
	if Input.is_action_pressed("forward"):   input_dir.z -= 1
	if Input.is_action_pressed("backward"):  input_dir.z += 1
	if Input.is_action_pressed("left"):      input_dir.x -= 1
	if Input.is_action_pressed("right"):     input_dir.x += 1
	if Input.is_action_pressed("fly_up"):    input_dir.y += 1
	if Input.is_action_pressed("fly_down"):  input_dir.y -= 1
	
	input_dir = input_dir.normalized()
	var direction = (transform.basis * input_dir).normalized()
	
	var current_speed = base_speed * (sprint_multiplier if Input.is_action_pressed("sprint") else 1.0)
	
	var target_velocity = direction * current_speed
	velocity = velocity.lerp(target_velocity, accel * delta)
	
	if input_dir.length() < 0.1:
		velocity = velocity.lerp(Vector3.ZERO, move_damping * delta)
	
	position += velocity * delta


func _update_raycast() -> void:
	# Only perform raycast when mouse is visible
	if Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		is_aiming_at_ground = false
		return
	
	var viewport = get_viewport()
	var mouse_pos = viewport.get_mouse_position()
	
	var ray_origin = project_ray_origin(mouse_pos)
	var ray_target = ray_origin + project_ray_normal(mouse_pos) * ray_length
	
	var query = PhysicsRayQueryParameters3D.create(ray_origin, ray_target)
	var result = get_world_3d().direct_space_state.intersect_ray(query)
	
	if result:
		is_aiming_at_ground = true
		current_aim_position = result.position
		DebugDraw3D.draw_sphere(current_aim_position, 0.25, Color.RED)
	else:
		is_aiming_at_ground = false


func _teleport_target() -> void:
	if is_aiming_at_ground and is_instance_valid(target_object):
		target_object.global_position = current_aim_position
		print("Target teleported to: ", current_aim_position)
