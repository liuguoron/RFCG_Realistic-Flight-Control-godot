extends VehicleModuleBase
class_name AssemblyFixtureModule

## Phase 2D test double. A module's only contract with the assembly is a handful
## of method names, so the lifecycle tests can exercise every failure branch
## without inventing a second production module.

## Set per-instance by the test (or by a definition slot's config, see
## module_configure); false makes module_initialize() fail on purpose.
@export var init_ok: bool = true
@export var tag: String = ""

var init_count: int = 0
var configure_count: int = 0
var step_count: int = 0
var shutdown_count: int = 0
var module_config: Resource = null


func module_configure(config: Resource) -> void:
	configure_count += 1
	module_config = config


func module_initialize(p_spec: VehicleModuleSpec, p_definition: VehicleDefinition,
		p_state: VehicleMotionState, p_command: VehicleCommand,
		p_accumulator: VehicleForceAccumulator) -> bool:
	init_count += 1
	return init_ok and super.module_initialize(p_spec, p_definition, p_state,
			p_command, p_accumulator)


func step_module(_dt: float) -> void:
	step_count += 1


func shutdown_module() -> void:
	shutdown_count += 1
	super.shutdown_module()
