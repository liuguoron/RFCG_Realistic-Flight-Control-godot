extends RefCounted
class_name RigAnchorResolver

## Phase 2D (2D-03): turns a visual semantic into ONE transform expressed in the
## VEHICLE BODY's local space.
##
## Coordinate contract (the whole point of this class):
##   * Every result is in BODY-LOCAL metres, right-handed, Godot axes:
##     +X right, +Y up, -Z forward.
##   * Node anchors are converted with
##     `body.global_transform.affine_inverse() * node.global_transform`, so a
##     rotated/scaled parent chain cannot leak into the result.
##   * Bone anchors use the Skeleton3D's GLOBAL pose of the bone
##     (`skeleton.global_transform * skeleton.get_bone_global_pose(i)`), not the
##     local pose: a skinned bone's local pose is relative to its parent bone and
##     is meaningless without the chain.
##   * Transform anchors are `parent_global * offset`, where `offset` is authored
##     in the parent's space - this is the "no node, just a point" case (exhaust,
##     hub, suspension point).
##   * Nothing here reads physics state or writes anything. A resolved transform
##     is a MOUNTING FACT, not a force application point: physics modules keep
##     their own authoritative positions (2B-01), and a visual rig swap must never
##     move a force.
##
## Missing is not zero: `resolve()` returns ok=false plus a machine code, and the
## caller must decide whether the anchor was required.

const KIND_NODE := &"node"
const KIND_BONE := &"bone"
const KIND_TRANSFORM := &"transform"

var _map: VisualRigMap = null
var _body: Node3D = null
var _visual_root_node: Node = null


func configure(rig_map: VisualRigMap, body: Node3D) -> void:
	_map = rig_map
	_body = body


func is_configured() -> bool:
	return _map != null and _body != null


func has_anchor(semantic: StringName) -> bool:
	return _map != null and _map.has_binding(semantic)


## Resolves one semantic into body-local space.
## Returns {"ok", "kind", "node", "transform", "error"}.
func resolve(semantic: StringName) -> Dictionary:
	var out := {
		"ok": false,
		"kind": &"",
		"node": null,
		"transform": Transform3D.IDENTITY,
		"error": "",
	}
	if _map == null or _body == null:
		out["error"] = "resolver is not configured"
		return out
	if not _map.has_binding(semantic):
		out["error"] = "no binding for '%s'" % semantic
		return out
	if not is_inside_tree(_body):
		out["error"] = "body '%s' is not inside the scene tree" % _body.name
		return out

	var kind := _map.kind_of(semantic)
	out["kind"] = kind
	var body_inv := _body.global_transform.affine_inverse()

	if kind == VisualRigMap.KIND_BONE:
		# VisualRigMap.resolve() needs the visual root; the resolver keeps it so
		# callers do not have to pass it on every call.
		var bone := _map.resolve(semantic, _visual_root())
		var skeleton := bone.get("node") as Skeleton3D
		var bone_index := int(bone.get("bone_index", -1))
		if skeleton == null:
			out["error"] = "bone anchors need a Skeleton3D at '%s'" % bone.get("path", "")
			return out
		if bone_index < 0:
			out["error"] = "skeleton has no bone '%s'" % bone.get("bone_name", "")
			return out
		var global_pose := skeleton.global_transform * skeleton.get_bone_global_pose(bone_index)
		out["node"] = skeleton
		out["bone_index"] = bone_index
		out["bone_name"] = String(bone.get("bone_name", ""))
		out["transform"] = body_inv * global_pose
		out["ok"] = true
		return out

	if kind == VisualRigMap.KIND_TRANSFORM:
		var spec := _map.transform_spec_of(semantic)
		var parent_path := NodePath(str(spec.get("parent", "")))
		var offset: Variant = spec.get("offset", Transform3D.IDENTITY)
		if not (offset is Transform3D):
			out["error"] = "transform binding '%s' has no Transform3D offset" % semantic
			return out
		var parent := _visual_root().get_node_or_null(parent_path) as Node3D
		if parent == null:
			out["error"] = "transform binding '%s' parent '%s' is not a Node3D" % [
				semantic, parent_path]
			return out
		out["node"] = parent
		out["transform"] = body_inv * (parent.global_transform * (offset as Transform3D))
		out["ok"] = true
		return out

	var node_path := _map.target_of(semantic)
	var node := _visual_root().get_node_or_null(node_path) as Node3D
	if node == null:
		out["error"] = "node binding '%s' -> '%s' did not resolve to a Node3D" % [
			semantic, node_path]
		return out
	out["node"] = node
	out["transform"] = body_inv * node.global_transform
	out["ok"] = true
	return out


## The visual root this resolver was configured with, if any.
func set_visual_root(root: Node) -> void:
	_visual_root_node = root


## True when the bound body is inside the scene tree (its global transform is
## then meaningful). Kept as a static helper so the resolver has no scene
## dependency of its own.
static func is_inside_tree(node: Node) -> bool:
	return node != null and node.is_inside_tree()


func _visual_root() -> Node:
	return _visual_root_node
