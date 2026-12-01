extends RefCounted
class_name MMTCFSFrame

## Per-physics-frame snapshot shared by the Phase-1 flight-control modules.
##
## The filter node fills this once per frame and hands it to every module, so the
## modules never have to reach into the rigid body themselves and the data flow
## stays one-directional: body -> frame -> controllers -> rotors.

## --- Timing -----------------------------------------------------------------
var dt: float = 0.0

## --- Airframe ---------------------------------------------------------------
## Phase 2C-01: the frame carries SNAPSHOTS, never nodes. state is the generic
## motion snapshot; xt is the airframe-specific feedback (tail arm, rotor RPM,
## radar space). No control module may read the rigid body any more.
var state: VehicleMotionState = null
var ext: MH6ControlExtension = null
var basis: Basis = Basis.IDENTITY
var local_vel: Vector3 = Vector3.ZERO
var local_ang_vel: Vector3 = Vector3.ZERO
var pitch_rad: float = 0.0
var roll_rad: float = 0.0
var current_alt: float = 0.0
var current_vy: float = 0.0
var speed_mag: float = 0.0

## --- Radar altimeter --------------------------------------------------------
var radar_alt: float = -1.0
var radar_hit: bool = false
var radar_start: Vector3 = Vector3.ZERO
var radar_end: Vector3 = Vector3.ZERO

## --- Pilot inputs (raw, before smoothing) -----------------------------------
var raw_col: float = 0.0
var raw_pitch: float = 0.0
var raw_roll: float = 0.0
var raw_yaw: float = 0.0

## --- Derived flight phase ---------------------------------------------------
var is_neutral_stick: bool = false
var is_flaring: bool = false
var flare_blend: float = 0.0

## --- Drivetrain -------------------------------------------------------------
var main_torque: float = 0.0


func clear() -> void:
	dt = 0.0
	state = null
	ext = null
	basis = Basis.IDENTITY
	local_vel = Vector3.ZERO
	local_ang_vel = Vector3.ZERO
	pitch_rad = 0.0
	roll_rad = 0.0
	current_alt = 0.0
	current_vy = 0.0
	speed_mag = 0.0
	radar_alt = -1.0
	radar_hit = false
	radar_start = Vector3.ZERO
	radar_end = Vector3.ZERO
	raw_col = 0.0
	raw_pitch = 0.0
	raw_roll = 0.0
	raw_yaw = 0.0
	is_neutral_stick = false
	is_flaring = false
	flare_blend = 0.0
	main_torque = 0.0
