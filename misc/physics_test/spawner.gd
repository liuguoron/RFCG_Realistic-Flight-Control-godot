extends Node3D

@export var object_scenes: Array[PackedScene] = []  # Recommended: 2~4 different scenes

@export_category("Spawn Settings")
@export_range(0.05, 2.0) var spawn_interval: float = 0.45

@export var enable_max_limit: bool = true
@export var max_active_bodies: int = 500

@export var enable_total_limit: bool = false
@export var max_total_spawns: int = 5000

@export_category("Pool Settings")
# Lower default value for better safety and performance.
@export var pool_size_per_type: int = 250
@export var auto_despawn_time: float = 120.0


const MAX_POOL_SIZE: int = 2100
# Recommended value for Project Settings → Physics → Jolt → Max Bodies
const RECOMMENDED_MAX_BODIES: int = 20000


var pools: Array = []           # Array[Array[RigidBody3D]] - one pool per scene type
var pool_sets: Array = []       # Array[Dictionary] - fast lookup per pool

var active_count: int = 0
var total_spawned: int = 0

var _timer: Timer


func _ready() -> void:
	if object_scenes.is_empty():
		push_error("Spawner: Please assign at least one PackedScene to object_scenes.")
		return

	var total_initial_bodies = object_scenes.size() * pool_size_per_type
	print("Creating initial object pools... Estimated %d RigidBody3D instances." % total_initial_bodies)
	
	if total_initial_bodies > 8000:
		push_warning("Large initial pool size detected. Consider increasing Physics → Jolt → Max Bodies in Project Settings.")

	# Initialize pools
	pools.resize(object_scenes.size())
	pool_sets.resize(object_scenes.size())
	
	for i in object_scenes.size():
		pools[i] = [] as Array[RigidBody3D]
		pool_sets[i] = {}
		_create_pool(object_scenes[i], pools[i], pool_sets[i], i)

	# Setup spawn timer
	_timer = Timer.new()
	add_child(_timer)
	_timer.wait_time = spawn_interval
	_timer.timeout.connect(_spawn_one)
	_timer.start()

	print("Multi-type Spawner initialized | Types: %d | Pool size: %d per type | Active limit: %d" % 
		[object_scenes.size(), pool_size_per_type, max_active_bodies])


func _create_pool(scene: PackedScene, pool: Array[RigidBody3D], pool_set: Dictionary, type_index: int) -> void:
	for i in pool_size_per_type:
		var body: RigidBody3D = scene.instantiate()
		body.freeze = true
		body.visible = false
		add_child(body)
		body.set_meta("type_index", type_index)
		pool.append(body)
		pool_set[body] = true


func _spawn_one() -> void:
	if enable_max_limit and active_count >= max_active_bodies:
		return
	if enable_total_limit and total_spawned >= max_total_spawns:
		return

	var type_index = randi() % object_scenes.size()
	var pool = pools[type_index]
	var pool_set = pool_sets[type_index]
	var scene = object_scenes[type_index]

	var body: RigidBody3D
	
	# Get from pool or instantiate new
	if not pool.is_empty():
		body = pool.pop_back()
		pool_set.erase(body)
	else:
		body = scene.instantiate()
		add_child(body)
		body.set_meta("type_index", type_index)

	_clear_cleanup_timer(body)

	# Activate body with random rotation for natural behavior
	body.freeze = false
	body.visible = true
	body.linear_velocity = Vector3.ZERO
	body.basis = Basis.from_euler(Vector3(
		randf_range(-PI, PI),
		randf_range(-PI, PI),
		randf_range(-PI, PI)
	))
	body.angular_velocity = Vector3(
		randf_range(-5.0, 5.0),
		randf_range(-5.0, 5.0),
		randf_range(-5.0, 5.0)
	)

	body.position = Vector3(
		randf_range(-1.0, 1.0),
		randf_range(0.2, 0.8),
		randf_range(-1.0, 1.0)
	)

	active_count += 1
	total_spawned += 1

	# Auto-despawn timer
	var cleanup := Timer.new()
	cleanup.wait_time = auto_despawn_time
	cleanup.one_shot = true
	cleanup.timeout.connect(_return_to_pool.bind(body))
	body.add_child(cleanup)
	body.set_meta("cleanup_timer", cleanup)
	cleanup.start()


func _return_to_pool(body: RigidBody3D) -> void:
	if not is_instance_valid(body):
		return

	_clear_cleanup_timer(body)
	active_count = max(active_count - 1, 0)

	body.freeze = true
	body.visible = false
	body.linear_velocity = Vector3.ZERO
	body.angular_velocity = Vector3.ZERO

	var type_index: int = body.get_meta("type_index", 0)
	var pool = pools[type_index]
	var pool_set = pool_sets[type_index]

	if not pool_set.has(body) and pool.size() < MAX_POOL_SIZE:
		pool.append(body)
		pool_set[body] = true
	else:
		body.queue_free()


func _clear_cleanup_timer(body: RigidBody3D) -> void:
	if not body.has_meta("cleanup_timer"):
		return
		
	var timer = body.get_meta("cleanup_timer") as Timer
	if is_instance_valid(timer):
		timer.stop()
		timer.queue_free()
		
	body.remove_meta("cleanup_timer")


func _process(_delta: float) -> void:
	DebugDraw2D.set_text("Scene Types", object_scenes.size())
	DebugDraw2D.set_text("Total Spawned", "%d%s" % [total_spawned, " / " + str(max_total_spawns) if enable_total_limit else ""])
	DebugDraw2D.set_text("Active", "%d / %d" % [active_count, max_active_bodies if enable_max_limit else 99999])
	
	for i in object_scenes.size():
		DebugDraw2D.set_text("Type %d Pool" % i, pools[i].size())
