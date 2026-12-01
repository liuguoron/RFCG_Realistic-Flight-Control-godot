extends RefCounted
class_name MH6ControlAllocation

## Phase 2C-05 — the MH-6 allocation table, as data.
##
## This is where every MH-6-specific control number lives. The allocator in
## `vehicle/framework/control/` is generic; it has no idea a tail rotor exists.
##
## Mapping (Phase 2C §4.3, one row per actuator channel):
##
##   vertical -> main collective      clamp [0, 1]
##   pitch    -> main cyclic pitch    clamp [-authority, +authority]
##   roll     -> main cyclic roll     clamp [-authority, +authority]
##   yaw      -> tail collective      clamp [min_tail_collective, max_tail_collective]
##
## WHY gain = 1.0 (and not the mixing coefficient): the MH-6 control law already
## emits *actuator-domain* values — the SAS authority limit and the tail limits are
## applied inside the FCS, which is where they belong (they are part of the control
## law, not of allocation). Declaring gain 1.0 + the same clamp reproduces the
## legacy numbers bit-for-bit, which is what AC10 requires. A future FCS that emits
## normalized [-1,1] effort can change the gain here without touching the allocator.
##
## The authority is NOT hard-coded: it is read from the live
## MMTHeliInputFilterComponent.max_sas_cyclic when the body configures the
## allocator, so tuning the SAS authority cannot silently desynchronise the table.

const PROFILE_ID: StringName = &"mh6.control.allocation"
const MIN_TAIL_COLLECTIVE: float = -0.4
const MAX_TAIL_COLLECTIVE: float = 1.0


## Builds the MH-6 allocation table for the given cyclic authority.
static func allocation_profile(authority: float) -> VehicleControlAllocationProfile:
	var profile := VehicleControlAllocationProfile.new()
	profile.profile_id = PROFILE_ID
	profile.vehicle_id = &"mh6_little_bird"

	var rows: Array[VehicleActuatorChannelDef] = [
		_row(VehicleCapabilities.CH_COLLECTIVE, VehicleControlDemand.CH_VERTICAL,
				"normalized main rotor collective [0,1]",
				"Vertical demand -> main rotor collective. 0 = no thrust, 1 = full.",
				0.0, 1.0, 0.0, 1.0),
		_row(VehicleCapabilities.CH_CYCLIC_PITCH, VehicleControlDemand.CH_PITCH,
				"normalized main rotor cyclic pitch [-a,a]",
				"Pitch demand -> longitudinal cyclic. Positive = nose down (disc tilts forward).",
				-authority, authority, -authority, authority),
		_row(VehicleCapabilities.CH_CYCLIC_ROLL, VehicleControlDemand.CH_ROLL,
				"normalized main rotor cyclic roll [-a,a]",
				"Roll demand -> lateral cyclic. Positive = right roll (disc tilts right).",
				-authority, authority, -authority, authority),
		_row(VehicleCapabilities.CH_TAIL_COLLECTIVE, VehicleControlDemand.CH_YAW,
				"normalized tail rotor collective [-0.4,1]",
				"Yaw demand -> tail collective. Positive = more anti-torque thrust (nose LEFT). Negative is legal.",
				MIN_TAIL_COLLECTIVE, MAX_TAIL_COLLECTIVE, MIN_TAIL_COLLECTIVE, MAX_TAIL_COLLECTIVE),
	]
	profile.allocation_rows = rows
	return profile


## The MH-6 definition, used only to check that the table writes channels this
## airframe actually declares (never to instantiate anything).
static func definition() -> VehicleDefinition:
	return VehicleModuleCatalog.mh6_definition()


static func _row(channel_id: StringName, demand_channel: StringName, unit: String,
		description: String, out_min: float, out_max: float,
		demand_min: float, demand_max: float) -> VehicleActuatorChannelDef:
	var row := VehicleActuatorChannelDef.new()
	row.channel_id = channel_id
	row.demand_channel = demand_channel
	row.unit = unit
	row.description = description
	row.gain = 1.0
	row.bias = 0.0
	row.output_min = out_min
	row.output_max = out_max
	row.demand_min = demand_min
	row.demand_max = demand_max
	# The FCS always publishes all four channels; if one ever goes missing the
	# actuator must not be commanded at all (never a silent zero).
	row.failure_policy = VehicleActuatorChannelDef.FailurePolicy.REJECT
	return row
