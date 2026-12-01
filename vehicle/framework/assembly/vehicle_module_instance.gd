extends RefCounted
class_name VehicleModuleInstance

## Phase 2D: one LIVE module inside one assembled vehicle.
##
## The declaration (VehicleModuleInstanceSpec) is static data; this object is the
## runtime side: which node implements the slot, whether that node was created by
## the assembly or bound from the host scene, what it is allowed to do, and where
## it currently is in the module lifecycle.
##
## `external` matters for rollback: a node the assembly created is freed on
## rollback, a node the host scene owns is only unbound. Freeing something the
## scene still references is how a "failed assembly" turns into a broken vehicle.

enum State {
	CREATED,
	BOUND,
	INITIALIZED,
	ACTIVE,
	DISABLED,
	SHUTDOWN,
	DESTROYED,
}

var instance_id: StringName = &""
var spec: VehicleModuleSpec = null
var declaration: VehicleModuleInstanceSpec = null
var config: Resource = null

## The node implementing this slot (null only before creation).
var node: Node = null

## True when the node came from the host scene instead of spec.module_scene.
var external: bool = false

## Anchor this slot was mounted at (name only; resolved through RigAnchorResolver).
var anchor_semantic: StringName = &""
var anchor_transform: Transform3D = Transform3D.IDENTITY

var state: State = State.CREATED
var errors: Array[Dictionary] = []

## Counts how often the module was initialized, so "double initialize" is a
## measurable fact instead of an assumption.
var initialize_count: int = 0


func initialize(declaration_in: VehicleModuleInstanceSpec) -> void:
	declaration = declaration_in
	spec = declaration_in.spec
	config = declaration_in.resolved_config()
	instance_id = declaration_in.resolved_id()


func mark(new_state: State) -> void:
	state = new_state


func add_error(code: String, message: String) -> void:
	errors.append({"severity": "ERROR", "code": code,
			"subject": String(instance_id), "message": message})


func is_usable() -> bool:
	return node != null and (state == State.INITIALIZED or state == State.ACTIVE)


func state_name() -> String:
	match state:
		State.CREATED: return "CREATED"
		State.BOUND: return "BOUND"
		State.INITIALIZED: return "INITIALIZED"
		State.ACTIVE: return "ACTIVE"
		State.DISABLED: return "DISABLED"
		State.SHUTDOWN: return "SHUTDOWN"
		State.DESTROYED: return "DESTROYED"
	return "?"


func describe() -> String:
	return "[%s] %s node=%s external=%s anchor=%s" % [
		String(instance_id),
		state_name(),
		node.name if node != null else "<none>",
		str(external),
		String(anchor_semantic) if anchor_semantic != &"" else "-",
	]
