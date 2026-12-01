extends Resource
class_name VehicleModuleSpec

## Description of ONE module: what it is, what capabilities it provides and
## needs, which channels it writes or consumes, and which scene implements it.
##
## A spec is static and shareable: the same spec can be referenced by many
## vehicle definitions. Runtime state (current RPM, energy left) lives in the
## instantiated module node, never here.
##
## Categories follow the design doc: propulsion produces power/torque, lift &
## thrust turn power into world forces, control turns intent into channels,
## assist only reshapes intent, utility does neither.

enum Category {
	PROPULSION,
	LIFT,
	THRUST,
	CONTROL,
	ASSIST,
	UTILITY,
}

## Must match the definition array the module is listed in.
@export var module_id: StringName = &""
@export var display_name: String = ""
@export var category: Category = Category.UTILITY
@export var version: int = 1

## Capability vocabulary: "<domain>.<object>[.<qualifier>]".
## The single source of truth is VehicleCapabilities.ALL; the validator reports
## CAP_UNKNOWN for anything outside it. See MODULE_COMPATIBILITY_MATRIX_V1.md.
@export var provides: Array[StringName] = []

## AND group: every entry must be provided by someone (module or ambient).
@export var requires: Array[StringName] = []

## OR group: at least ONE entry must be provided. Empty means "no OR requirement".
## Deliberately a single flat group: a module that needs two INDEPENDENT OR
## groups is really two modules, and pretending otherwise is how capability
## lists turn into boolean algebra nobody can debug. Phase 1.1 decision.
@export var requires_any: Array[StringName] = []

@export var conflicts: Array[StringName] = []

## Channels this module WRITES (control modules) or READS (lift/thrust modules).
## Channel names are the machine-facing half of the contract; VehicleCommand is
## the pilot-facing half and never contains them.
@export var provides_channels: Array[StringName] = []
@export var requires_channels: Array[StringName] = []

## Assist only: which channels this assist rewrites.
## "channel.*" is an ABSOLUTE command (last writer wins, priority decides order);
## "bias.*" is an ADDITIVE correction (everyone's contribution is summed).
## Two assists rewriting the same absolute channel at the same priority is
## ambiguous, so the validator reports ASSIST_PRIORITY_AMBIGUOUS.
@export var modifies_channels: Array[StringName] = []

## Assist only: lower runs first. Equal priority + shared absolute channel is a
## warning, not an error, because a vehicle with one assist never hits it.
@export var assist_priority: int = 0

## Empty array means "all tiers" - an explicit convention, not an omission.
@export var supported_tiers: Array[int] = []

## Runtime node. Must not be a RigidBody3D: the vehicle owns exactly one body.
@export var module_scene: PackedScene = null

## Phase 2D: how the assembly obtains the runtime node for this spec.
##
##   SCENE_INSTANCE  instantiate `module_scene` (the normal case).
##   EXTERNAL_NODE   the node already exists in the vehicle scene and the
##                   assembly BINDS it. Required for airframes whose components
##                   carry per-scene editor wiring (the MH-6 is the reference:
##                   its rotors, turboshaft and input filter are authored nodes
##                   with node_path exports and collision shapes, not something a
##                   definition can instantiate).
##
## This is not a loophole: an EXTERNAL_NODE spec still declares its capabilities,
## channels and dependency edges, so the same validation runs. It only moves the
## creation responsibility to the scene author, and the assembly records the fact
## in its report (created vs bound), which would be a lie to hide.
enum AssemblyMode {
	SCENE_INSTANCE,
	EXTERNAL_NODE,
}

@export var assembly_mode: AssemblyMode = AssemblyMode.SCENE_INSTANCE

## Phase 2D: when true the slot must name an attachment anchor and the anchor
## must resolve, otherwise the assembly fails (missing mount point). Force and
## control modules that are meaningless without a physical location set this.
@export var requires_attachment: bool = false

## Module specific parameter resource (optional; opaque to the framework).
@export var module_config: Resource = null


func supports_tier(tier: int) -> bool:
	return supported_tiers.is_empty() or supported_tiers.has(tier)


func validate_spec() -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if module_id == &"":
		problems.append(_problem("MOD_MISSING_ID", "", "module_id is empty"))
	if display_name.is_empty():
		problems.append(_problem("MOD_MISSING_NAME", String(module_id), "display_name is empty"))
	if module_scene == null and assembly_mode == AssemblyMode.SCENE_INSTANCE:
		problems.append(_problem("MODULE_SCENE_MISSING", String(module_id),
				"module_scene is null and assembly_mode is SCENE_INSTANCE"))
	if module_scene != null and assembly_mode == AssemblyMode.EXTERNAL_NODE:
		# Harmless but confusing: the scene would never be used.
		problems.append(_problem("MODULE_SCENE_UNUSED", String(module_id),
				"assembly_mode is EXTERNAL_NODE but a module_scene is set; it will be ignored"))
		problems[-1]["severity"] = "WARNING"
	if provides.is_empty():
		problems.append(_problem("MOD_NO_CAPABILITY", String(module_id), "provides is empty"))
	if category == Category.CONTROL and provides_channels.is_empty():
		problems.append(_problem("MOD_CONTROL_NO_CHANNEL", String(module_id),
				"control module writes no channel"))
	# No MOD_FORCE_NO_CHANNEL: a force module may legitimately be passive (wing
	# lift depends on airspeed, not on a command). A controller writing a channel
	# that nothing consumes is caught by CHANNEL_UNCONSUMED instead.
	return problems


func _problem(code: String, subject: String, message: String) -> Dictionary:
	return {"severity": "ERROR", "code": code, "subject": subject, "message": message}
