extends Node
class_name VehicleModuleBase

## Interface every runtime module node follows. Phase 1 defines it; Phase 2
## implements concrete modules. Nothing here touches physics: modules receive
## the frame's data, write channels or push force contributions, and that is all.
##
## The split between `spec` (static, shared) and the node (runtime, per vehicle)
## is deliberate: a module scene is instantiated once per vehicle, while its spec
## resource is shared by every vehicle that uses that module.

## Must match VehicleModuleSpec.module_id for the module this node implements.
@export var module_id: StringName = &""

var spec: VehicleModuleSpec = null
var definition: VehicleDefinition = null
var motion_state: VehicleMotionState = null
var command: VehicleCommand = null
var accumulator: VehicleForceAccumulator = null

var _initialized: bool = false


## Called once, before the first physics step. Store references, read static
## configuration, allocate scratch buffers. Do NOT read or write physics here.
func module_initialize(
		p_spec: VehicleModuleSpec,
		p_definition: VehicleDefinition,
		p_state: VehicleMotionState,
		p_command: VehicleCommand,
		p_accumulator: VehicleForceAccumulator) -> bool:
	spec = p_spec
	definition = p_definition
	motion_state = p_state
	command = p_command
	accumulator = p_accumulator
	if spec != null and module_id == &"":
		module_id = spec.module_id
	_initialized = true
	return true


func is_initialized() -> bool:
	return _initialized


## Per physics step. Override in concrete modules.
## Order inside the frame is owned by the vehicle runtime (design doc §4):
##   input -> command -> control modules write channels -> lift/thrust modules
##   push contributions -> owner applies the accumulator.
func step_module(_dt: float) -> void:
	pass


## Called once when the vehicle is torn down. Release references, stop timers.
func shutdown_module() -> void:
	_initialized = false
	spec = null
	definition = null
	motion_state = null
	command = null
	accumulator = null
