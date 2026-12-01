extends Resource
class_name VisualRigMap

## Semantic name -> visual target. Mapping only; never physics.
##
## The point of the indirection: a module says "I spin something called
## `rotor.main`" and the artist's model provides whatever node or bone is
## actually there. Neither side hardcodes `$MainRotor` or a node path, which is
## what makes two different models interchangeable.
##
## TWO BINDING KINDS (Phase 1.1):
##   NODE - a plain scene node: `bindings["rotor.main"] = ^"Body/MainRotor"`.
##   BONE - a bone inside a Skeleton3D. A bone is NOT a Node, so
##          get_node_or_null() can never reach it; it needs
##          `bone_bindings["rotor.main"] = {"skeleton": ^"Body/Armature",
##                                           "bone": "MainRotor"}`.
## Choose BONE when the part is skinned/rigged; choose NODE when the part is a
## separate node (or when a BoneAttachment3D was authored to expose the bone as
## a node - then a plain NODE binding is simpler and both work).
##
## PATHS ARE RELATIVE TO THE ROOT PASSED TO bind_all(). If the visual scene root
## is `VehicleVisualRoot`, the binding for its child is `MainRotor`, NOT
## `VehicleVisualRoot/MainRotor`. Absolute paths break the moment the scene is
## instanced under a different parent.
##
## Missing bindings are normal for optional parts (a fixed wing has no tail
## rotor) so the map distinguishes required from optional.

const KIND_NODE := &"node"
const KIND_BONE := &"bone"
## Phase 2D: a point that exists as a TRANSFORM, not as a node - an exhaust
## mouth, a rotor hub, a suspension pickup. Inventing a Marker3D for every such
## point forces the artist to author empties that carry no art, and puts a node
## between the definition and the geometry. A transform binding is
## {"parent": NodePath, "offset": Transform3D}, with `offset` authored in the
## parent's space.
const KIND_TRANSFORM := &"transform"

## semantic -> NodePath relative to the visual root.
@export var bindings: Dictionary = {}

## semantic -> {"skeleton": NodePath relative to the visual root,
##              "bone": StringName}
@export var bone_bindings: Dictionary = {}

## semantic -> {"parent": NodePath relative to the visual root,
##              "offset": Transform3D in the parent's space}
@export var transform_bindings: Dictionary = {}

## semantic -> transform kind: "spin", "tilt", "glow", "visibility".
## Purely informational for the visual binder; unknown kinds are ignored.
@export var transforms: Dictionary = {}

## Missing these is an ERROR at validation time.
@export var required_bindings: Array[StringName] = []

## Missing these is a warning only.
@export var optional_bindings: Array[StringName] = []


func has_binding(semantic: StringName) -> bool:
	return bindings.has(semantic) or bone_bindings.has(semantic) \
			or transform_bindings.has(semantic)


func kind_of(semantic: StringName) -> StringName:
	if bone_bindings.has(semantic):
		return KIND_BONE
	if transform_bindings.has(semantic):
		return KIND_TRANSFORM
	if bindings.has(semantic):
		return KIND_NODE
	return &""


func target_of(semantic: StringName) -> NodePath:
	if not bindings.has(semantic):
		return NodePath()
	var value: Variant = bindings[semantic]
	if value is NodePath:
		return value as NodePath
	if value is String:
		return NodePath(value as String)
	return NodePath()


func bone_spec_of(semantic: StringName) -> Dictionary:
	if not bone_bindings.has(semantic):
		return {}
	var value: Variant = bone_bindings[semantic]
	if value is Dictionary:
		return value as Dictionary
	return {}


## {"parent": NodePath, "offset": Transform3D} for a transform binding, else {}.
func transform_spec_of(semantic: StringName) -> Dictionary:
	if not transform_bindings.has(semantic):
		return {}
	var value: Variant = transform_bindings[semantic]
	if value is Dictionary:
		return value as Dictionary
	return {}


func transform_of(semantic: StringName) -> StringName:
	if not transforms.has(semantic):
		return &""
	return StringName(str(transforms[semantic]))


## Resolves ONE binding against a real visual root.
## Returns {"kind", "node", "bone_index", "bone_name", "path"}; node/bone_index
## are null / -1 when unresolved. Never throws.
func resolve(semantic: StringName, visual_root: Node) -> Dictionary:
	var out := {
		"kind": kind_of(semantic),
		"node": null,
		"bone_index": -1,
		"bone_name": &"",
		"path": NodePath(),
	}
	if visual_root == null or not has_binding(semantic):
		return out
	if bone_bindings.has(semantic):
		var spec := bone_spec_of(semantic)
		var skel_path := NodePath(str(spec.get("skeleton", "")))
		var bone_name := StringName(str(spec.get("bone", "")))
		out["bone_name"] = bone_name
		out["path"] = skel_path
		var skel := visual_root.get_node_or_null(skel_path) as Skeleton3D
		if skel == null:
			return out
		out["node"] = skel
		out["bone_index"] = skel.find_bone(String(bone_name))
		return out
	var path := target_of(semantic)
	out["path"] = path
	if transform_bindings.has(semantic):
		out["path"] = NodePath(str(transform_spec_of(semantic).get("parent", "")))
		out["node"] = visual_root.get_node_or_null(out["path"])
		return out
	out["node"] = visual_root.get_node_or_null(path)
	return out


## Resolves every binding against a real visual root.
## Returns diagnostics; never throws, never stops at the first miss, and never
## touches the physics side.
func bind_all(visual_root: Node) -> Array[Dictionary]:
	var diagnostics: Array[Dictionary] = []
	if visual_root == null:
		diagnostics.append(_diag("WARNING", "VISUAL_ROOT_MISSING", "",
				"visual root is null; no binding could be resolved"))
		return diagnostics

	for semantic: StringName in required_bindings:
		if not has_binding(semantic):
			diagnostics.append(_diag("ERROR", "VISUAL_BINDING_MISSING", String(semantic),
					"required binding '%s' has no target" % semantic))

	var required := {}
	for semantic: StringName in required_bindings:
		required[semantic] = true

	for key: Variant in bindings.keys():
		var semantic := StringName(str(key))
		if not VisualSemantics.is_known(semantic):
			diagnostics.append(_diag("ERROR" if required.has(semantic) else "WARNING",
					"VISUAL_SEMANTIC_UNKNOWN", String(semantic),
					"binding '%s': %s" % [semantic, VisualSemantics.validate_semantic(semantic)]))
		if bone_bindings.has(semantic):
			diagnostics.append(_diag("ERROR", "VISUAL_BINDING_DUPLICATE", String(semantic),
					"binding '%s' is declared as both node and bone" % semantic))
			continue
		var path := target_of(semantic)
		if path.is_empty():
			diagnostics.append(_diag("ERROR", "VISUAL_BINDING_INVALID", String(semantic),
					"binding '%s' has an empty or non-path target" % semantic))
			continue
		if visual_root.get_node_or_null(path) == null:
			# Required means required: a declared-but-unresolvable required
			# binding is a broken model, not a hint (Phase 1.1.1).
			var sev := "ERROR" if required.has(semantic) else "WARNING"
			diagnostics.append(_diag(sev, "VISUAL_BINDING_UNRESOLVED", String(semantic),
					"binding '%s' -> '%s' was not found in the visual scene" % [semantic, path]))

	for key: Variant in bone_bindings.keys():
		var semantic := StringName(str(key))
		if not VisualSemantics.is_known(semantic):
			diagnostics.append(_diag("ERROR" if required.has(semantic) else "WARNING",
					"VISUAL_SEMANTIC_UNKNOWN", String(semantic),
					"binding '%s': %s" % [semantic, VisualSemantics.validate_semantic(semantic)]))
		var resolved := resolve(semantic, visual_root)
		if StringName(str(bone_spec_of(semantic).get("bone", ""))) == &"":
			diagnostics.append(_diag("ERROR", "VISUAL_BONE_NAME_MISSING", String(semantic),
					"bone binding '%s' has no bone name" % semantic))
			continue
		if resolved["node"] == null:
			diagnostics.append(_diag("ERROR", "VISUAL_SKELETON_MISSING", String(semantic),
					"bone binding '%s' points at '%s', which is not a Skeleton3D in the visual scene" % [
						semantic, resolved["path"]]))
			continue
		if int(resolved["bone_index"]) < 0:
			diagnostics.append(_diag("ERROR", "VISUAL_BONE_NOT_FOUND", String(semantic),
					"bone binding '%s': skeleton '%s' has no bone '%s'" % [
						semantic, resolved["path"], resolved["bone_name"]]))

	for key: Variant in transform_bindings.keys():
		var semantic := StringName(str(key))
		if not VisualSemantics.is_known(semantic):
			diagnostics.append(_diag("ERROR" if required.has(semantic) else "WARNING",
					"VISUAL_SEMANTIC_UNKNOWN", String(semantic),
					"binding '%s': %s" % [semantic, VisualSemantics.validate_semantic(semantic)]))
		if bindings.has(semantic) or bone_bindings.has(semantic):
			diagnostics.append(_diag("ERROR", "VISUAL_BINDING_DUPLICATE", String(semantic),
					"binding '%s' is declared more than once (node/bone/transform)" % semantic))
			continue
		var spec := transform_spec_of(semantic)
		var parent_path := NodePath(str(spec.get("parent", "")))
		if parent_path.is_empty():
			diagnostics.append(_diag("ERROR", "VISUAL_TRANSFORM_PARENT_MISSING", String(semantic),
					"transform binding '%s' has no parent path" % semantic))
			continue
		if not (spec.get("offset", null) is Transform3D):
			diagnostics.append(_diag("ERROR", "VISUAL_TRANSFORM_OFFSET_INVALID", String(semantic),
					"transform binding '%s' offset is not a Transform3D" % semantic))
			continue
		if visual_root.get_node_or_null(parent_path) == null:
			diagnostics.append(_diag("ERROR" if required.has(semantic) else "WARNING",
					"VISUAL_TRANSFORM_PARENT_UNRESOLVED", String(semantic),
					"transform binding '%s' parent '%s' was not found" % [semantic, parent_path]))

	for semantic: StringName in optional_bindings:
		if not has_binding(semantic):
			diagnostics.append(_diag("INFO", "VISUAL_OPTIONAL_MISSING", String(semantic),
					"optional binding '%s' is not set" % semantic))
	return diagnostics


func _diag(severity: String, code: String, subject: String, message: String) -> Dictionary:
	return {"severity": severity, "code": code, "subject": subject, "message": message}
