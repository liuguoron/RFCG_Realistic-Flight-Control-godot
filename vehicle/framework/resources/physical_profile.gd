extends Resource
class_name PhysicalProfile

## Static physical parameters of a vehicle. Read by the body owner once at spawn.
##
## These describe the MACHINE, not the model: mesh mass and mesh centre never
## feed these values (Blender convention doc, §5). A zero value means "do not
## override the rigid body": mass = 0 keeps the body's own mass, inertia = ZERO
## lets Godot compute it from the collision shapes.
##
## Note: the MH-6 has an `enable_custom_inertia` / `custom_inertia` pair that is
## never enabled anywhere in the project (Phase 0 audit §8.4.7). This contract
## states the intent explicitly instead of relying on a flag nobody sets.

## kg, 0 = keep the body's mass.
@export var mass: float = 0.0
## metres, body local.
@export var center_of_mass_offset: Vector3 = Vector3.ZERO
## kg*m^2 on the principal axes, ZERO = automatic.
@export var inertia: Vector3 = Vector3.ZERO
## 1/s.
@export var linear_damp: float = 0.0
## 1/s.
@export var angular_damp: float = 0.0
@export var gravity_scale: float = 1.0
@export var collision_layer: int = 1
@export var collision_mask: int = 1

## Phase 2D: collision LAYERS are part of the scene's interaction design (what
## this vehicle may hit and who may hit it), not of its mass properties. Applying
## a default 1/1 over an authored layer would silently change gameplay, so the
## assembly only writes them when a profile explicitly asks for it.
@export var apply_collision_layers: bool = false


func validate_profile() -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if mass < 0.0:
		problems.append(_problem("PHYS_MASS_NEGATIVE", "mass %.2f" % mass))
	if inertia.x < 0.0 or inertia.y < 0.0 or inertia.z < 0.0:
		problems.append(_problem("PHYS_INERTIA_NEGATIVE", str(inertia)))
	if gravity_scale < 0.0:
		problems.append(_problem("PHYS_GRAVITY_NEGATIVE", "%.2f" % gravity_scale))
	if linear_damp < 0.0 or angular_damp < 0.0:
		problems.append(_problem("PHYS_DAMP_NEGATIVE", "linear %.2f angular %.2f" % [linear_damp, angular_damp]))
	return problems


func _problem(code: String, message: String) -> Dictionary:
	return {"severity": "ERROR", "code": code, "subject": "physical_profile", "message": message}
