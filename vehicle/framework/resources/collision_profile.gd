extends Resource
class_name CollisionProfile

## Collision description of a vehicle, deliberately INDEPENDENT of the visual
## scene.
##
## Why it is not a group name inside the model (Phase 1.1.1 fix):
## `collision_profile` used to be a StringName pointing at a CollisionProxy group
## inside the visual scene. That made collision exist only if a model existed —
## a vehicle with no art could not be collided, and re-exporting the model could
## silently change the physics. Collision is a property of the vehicle, not of
## its appearance.
##
## What this resource may contain:
##   - `shapes` + `transforms`: primitive Shape3D resources (Box/Capsule/Cylinder/
##     ConvexPolygon) with an explicit body-local transform. This is the primary,
##     fully independent form.
##   - `proxy_scene`: an optional separate scene that contains ONLY
##     CollisionShape3D/MeshInstance proxy nodes. It is a convenience for complex
##     hulls, still decoupled from the visual model. A visual scene must never be
##     used here.
##
## What stays in PhysicalProfile: mass, centre of mass, inertia, damping,
## collision layer/mask. Those are physics-wide properties, not shape geometry.
##
## Not implemented here (later phase): turning these shapes into real
## CollisionShape3D nodes on a body. This file only defines the contract.

@export var collision_id: StringName = &"default"

## Optional independent collision scene. Must not be the visual scene.
@export var proxy_scene: PackedScene = null

@export var shapes: Array[Shape3D] = []
## Body-local transform of each shape; must have the same length as `shapes`.
@export var transforms: Array[Transform3D] = []


func shape_count() -> int:
	return shapes.size()


func shape_at(index: int) -> Shape3D:
	if index < 0 or index >= shapes.size():
		return null
	return shapes[index]


func transform_at(index: int) -> Transform3D:
	if index < 0 or index >= transforms.size():
		return Transform3D.IDENTITY
	return transforms[index]


## Structural checks only, no physics. Returns [{severity, code, subject, message}].
func validate_collision() -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if collision_id == &"":
		problems.append(_problem("COLL_MISSING_ID", "", "collision_id is empty"))
	if shapes.is_empty() and proxy_scene == null:
		# Phase 2D: an empty profile is legitimate when the airframe authors its
		# colliders in the scene (the MH-6 ships 18 CollisionShape3D nodes). The
		# assembly reports ASSEMBLY_COLLISION_AUTHORED for that case; only a
		# vehicle that ends up with NO collider at all is an error, and the
		# assembly is the only place that can see both sources.
		problems.append(_problem("COLL_NO_SHAPES", String(collision_id),
				"no shapes and no proxy_scene declared; colliders must come from the scene",
				"WARNING"))
	if not shapes.is_empty() and shapes.size() != transforms.size():
		problems.append(_problem("COLL_SHAPE_TRANSFORM_MISMATCH", String(collision_id),
				"%d shapes but %d transforms" % [shapes.size(), transforms.size()]))
	for i: int in shapes.size():
		if shapes[i] == null:
			problems.append(_problem("COLL_NULL_SHAPE", "%s[%d]" % [collision_id, i],
					"shapes[%d] is null" % i))
	return problems


func describe() -> String:
	return "collision=%s shapes=%d proxy=%s" % [
		collision_id, shapes.size(), "yes" if proxy_scene != null else "no"]


func _problem(code: String, subject: String, message: String,
		severity: String = "ERROR") -> Dictionary:
	return {"severity": severity, "code": code, "subject": subject, "message": message}
