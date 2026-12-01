extends RefCounted
class_name VehicleCapabilities

## The ONE capability vocabulary. Every module spec, every doc, every test uses
## these strings and nothing else.
##
## Why a code file and not a wiki page: a typo in a capability string used to
## fail silently - the validator saw "no provider" and the author saw a correct
## looking list. Now the validator can call is_known() and report CAP_UNKNOWN.
##
## Grammar: "<domain>.<object>[.<qualifier>]", lowercase, dots only.
##
## Domains
##   energy.*    an energy FORM the vehicle carries (storage)
##   power.*     a power TRANSMISSION a module can deliver or consume
##   lift.*      the shape of lifting force a module produces
##   thrust.*    the shape of propulsive force a module produces
##   control.*   an axis/effector authority the control module exposes
##   channel.*   a concrete command channel written by control, read by effectors
##   bias.*      an ADDITIVE correction channel (assists only)
##   motion_state.* / measure.* / visual.*  framework provided (ambient)

# --- energy forms (storage modules) -----------------------------------------
const ENERGY_ELECTRIC := &"energy.electric"
const ENERGY_FUEL := &"energy.fuel"
const ENERGY_NONE := &"energy.none"

# --- power transmission -----------------------------------------------------
## Mechanical shaft torque (turboshaft, piston, gearbox output).
const POWER_SHAFT := &"power.shaft"
## Electric bus (battery -> motor -> propeller).
const POWER_ELECTRIC := &"power.electric"

# --- lift -------------------------------------------------------------------
const LIFT_COLLECTIVE_ROTOR := &"lift.collective_rotor"
const LIFT_VERTICAL := &"lift.vertical"
const LIFT_WING := &"lift.wing"
const LIFT_ANTI_GRAVITY := &"lift.anti_gravity"

# --- thrust -----------------------------------------------------------------
const THRUST_FORWARD := &"thrust.forward"
const THRUST_VECTOR := &"thrust.vector"
const THRUST_DIRECTIONAL := &"thrust.directional"
const PROPULSION_THRUST := &"propulsion.thrust"

# --- control authority ------------------------------------------------------
const CONTROL_PITCH := &"control.pitch"
const CONTROL_ROLL := &"control.roll"
const CONTROL_YAW := &"control.yaw"
const CONTROL_THROTTLE := &"control.throttle"
const CONTROL_COLLECTIVE := &"control.collective"
const CONTROL_SURFACES := &"control.surfaces"

# --- command channels -------------------------------------------------------
const CH_COLLECTIVE := &"channel.collective"
const CH_CYCLIC_PITCH := &"channel.cyclic_pitch"
const CH_CYCLIC_ROLL := &"channel.cyclic_roll"
const CH_TAIL_COLLECTIVE := &"channel.tail_collective"
const CH_MOTOR_MIX_0 := &"channel.motor_mix_0"
const CH_MOTOR_MIX_1 := &"channel.motor_mix_1"
const CH_MOTOR_MIX_2 := &"channel.motor_mix_2"
const CH_MOTOR_MIX_3 := &"channel.motor_mix_3"
const CH_ELEVATOR := &"channel.elevator"
const CH_AILERON_LEFT := &"channel.aileron_left"
const CH_AILERON_RIGHT := &"channel.aileron_right"
const CH_RUDDER := &"channel.rudder"
const CH_THROTTLE := &"channel.throttle"
const CH_LIFT_BIAS := &"channel.lift_bias"
const CH_TILT_X := &"channel.tilt_x"
const CH_TILT_Z := &"channel.tilt_z"
const CH_YAW_TORQUE := &"channel.yaw_torque"

# --- additive assist channels ----------------------------------------------
const BIAS_PITCH := &"bias.pitch"
const BIAS_ROLL := &"bias.roll"
const BIAS_YAW := &"bias.yaw"
const BIAS_COLLECTIVE := &"bias.collective"

# --- assist capabilities ----------------------------------------------------
const ASSIST_STABILITY := &"assist.stability"
const ASSIST_HOVER := &"assist.hover"
const ASSIST_ALT_HOLD := &"assist.altitude_hold"
const ASSIST_HEADING_HOLD := &"assist.heading_hold"
const ASSIST_SPEED_HOLD := &"assist.speed_hold"
const ASSIST_ENERGY := &"assist.energy_management"

# --- ambient (framework provided, no module may claim to provide them) ------
const AMBIENT := [
	&"motion_state.orientation",
	&"motion_state.velocity",
	&"motion_state.altitude",
	&"measure.ground_contact",
	&"measure.airspeed",
]

const ALL := [
	ENERGY_ELECTRIC, ENERGY_FUEL, ENERGY_NONE,
	POWER_SHAFT, POWER_ELECTRIC,
	LIFT_COLLECTIVE_ROTOR, LIFT_VERTICAL, LIFT_WING, LIFT_ANTI_GRAVITY,
	THRUST_FORWARD, THRUST_VECTOR, THRUST_DIRECTIONAL, PROPULSION_THRUST,
	CONTROL_PITCH, CONTROL_ROLL, CONTROL_YAW, CONTROL_THROTTLE,
	CONTROL_COLLECTIVE, CONTROL_SURFACES,
	CH_COLLECTIVE, CH_CYCLIC_PITCH, CH_CYCLIC_ROLL, CH_TAIL_COLLECTIVE,
	CH_MOTOR_MIX_0, CH_MOTOR_MIX_1, CH_MOTOR_MIX_2, CH_MOTOR_MIX_3,
	CH_ELEVATOR, CH_AILERON_LEFT, CH_AILERON_RIGHT, CH_RUDDER, CH_THROTTLE,
	CH_LIFT_BIAS, CH_TILT_X, CH_TILT_Z, CH_YAW_TORQUE,
	BIAS_PITCH, BIAS_ROLL, BIAS_YAW, BIAS_COLLECTIVE,
	ASSIST_STABILITY, ASSIST_HOVER, ASSIST_ALT_HOLD, ASSIST_HEADING_HOLD,
	ASSIST_SPEED_HOLD, ASSIST_ENERGY,
	&"motion_state.orientation", &"motion_state.velocity",
	&"motion_state.altitude", &"measure.ground_contact", &"measure.airspeed",
]


static func is_known(capability: StringName) -> bool:
	return ALL.has(capability)


static func is_ambient(capability: StringName) -> bool:
	return AMBIENT.has(capability)


## True for capabilities that only describe "the vehicle is affected by
## something" and therefore may legitimately have no provider at all.
## bias.* channels stack instead of overwriting (assist layering, Phase 1.1).
static func is_bias(capability: StringName) -> bool:
	return String(capability).begins_with("bias.")


## True only for absolute ("wire") channels. bias.* is deliberately NOT a wire:
## it stacks instead of overwriting, so it may never be provided or required --
## only modified. Keeping the two predicates apart is what makes
## CHANNEL_KIND_INVALID and the assist ordering rule agree (Phase 1.1.1).
static func is_channel(capability: StringName) -> bool:
	return String(capability).begins_with("channel.")


static func name_of_list(list: Array[StringName]) -> String:
	var parts: PackedStringArray = []
	for item: StringName in list:
		parts.append(String(item))
	return ", ".join(parts)
