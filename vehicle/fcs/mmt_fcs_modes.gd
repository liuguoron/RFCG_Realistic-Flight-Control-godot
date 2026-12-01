extends RefCounted
class_name MMTCFSModeManager

## FlightModeManager (V2.1).
##
## Decides what the aircraft does once the pilot lets go of the cyclic. The mode
## never takes authority away from the pilot: any cyclic input puts the aircraft
## straight back into MANUAL.
##
## | Mode         | Released-stick behaviour                                        |
## |--------------|-----------------------------------------------------------------|
## | MANUAL       | Direct control. The stick commands cyclic, not an attitude.      |
## |              | Released = zero cyclic: the airframe keeps whatever motion it    |
## |              | has and does NOT level itself.                                   |
## | SAS          | Attitude hold: freezes the attitude captured on release.         |
## | HOVER_ASSIST | Velocity loop removes horizontal drift (full authority).         |
## | CRUISE       | Holds the trim attitude captured on entry; no stall-braking.     |
##
## V2.1 changes over Phase 1:
## * AUTO now has a speed hysteresis band, so HOVER_ASSIST and CRUISE no longer
##   flip-flop around a single threshold.
## * CRUISE captures the trim pitch on entry instead of forcing a level nose.
## * The mode only *selects behaviour*; control authority is the velocity /
##   attitude controllers' business, never a side effect of the mode name.
##
## Phase 1 does NOT split attitude and rate loops yet: all four modes still feed
## the same single-loop PD downstream. What changes is *which target* that loop
## is given and, crucially, that the velocity loop is now a mode of its own
## instead of being silently mixed into every release.

enum Mode {
	MANUAL,
	SAS,
	HOVER_ASSIST,
	CRUISE,
}

## Pilot-selectable policy. AUTO reproduces the legacy behaviour (hover assist
## when slow, cruise when fast).
enum Policy {
	AUTO,
	SAS,
	HOVER_ASSIST,
	CRUISE,
	MANUAL,
}

const MODE_NAMES := {
	Mode.MANUAL: "MANUAL",
	Mode.SAS: "SAS",
	Mode.HOVER_ASSIST: "HOVER ASSIST",
	Mode.CRUISE: "CRUISE",
}

const POLICY_NAMES := ["AUTO", "SAS", "HOVER ASSIST", "CRUISE", "MANUAL"]

## AUTO switches HOVER_ASSIST -> CRUISE above `engage_speed` and back only below
## this fraction of it. A single threshold made the two modes chatter every time
## the aircraft hovered around 12 m/s.
const CRUISE_EXIT_FACTOR := 0.8

var mode: int = Mode.MANUAL
var policy: int = Policy.AUTO

## Attitude captured when the assist loops take over (or when the stick is
## released), used as the hold target by SAS.
var hold_pitch: float = 0.0
var hold_roll: float = 0.0

## Pitch trim captured when CRUISE is entered. CRUISE holds this instead of
## levelling the nose, so entering cruise does not change the flight path.
var cruise_pitch: float = 0.0

## True on the physics frame the stick was released.
var released_now: bool = false
## True on the physics frame the mode changed.
var entered_mode: bool = false

var _prev_mode: int = Mode.MANUAL
var _was_neutral: bool = true
var _auto_cruise: bool = false


## Returns the mode for this frame.
func update(is_neutral: bool, speed_mag: float, engage_speed: float, pitch_rad: float, roll_rad: float) -> int:
	released_now = is_neutral and not _was_neutral
	_was_neutral = is_neutral

	var new_mode: int = Mode.MANUAL
	if not is_neutral:
		new_mode = Mode.MANUAL
	else:
		match policy:
			Policy.MANUAL:
				new_mode = Mode.MANUAL
			Policy.SAS:
				new_mode = Mode.SAS
			Policy.HOVER_ASSIST:
				new_mode = Mode.HOVER_ASSIST
			Policy.CRUISE:
				new_mode = Mode.CRUISE
			_:
				new_mode = _auto_mode(speed_mag, engage_speed)

	var changed: bool = new_mode != _prev_mode
	if changed or released_now:
		# Capture the attitude the aircraft is holding at the switch / release so
		# SAS can freeze it without a target step.
		hold_pitch = pitch_rad
		hold_roll = roll_rad
		if new_mode == Mode.CRUISE:
			cruise_pitch = pitch_rad
	entered_mode = changed
	_prev_mode = new_mode
	mode = new_mode
	return mode


## AUTO policy with hysteresis: enter CRUISE above the engage speed, leave it only
## below CRUISE_EXIT_FACTOR * engage speed.
func _auto_mode(speed_mag: float, engage_speed: float) -> int:
	var speed: float = maxf(speed_mag, 0.0)
	if _auto_cruise:
		if speed < engage_speed * CRUISE_EXIT_FACTOR:
			_auto_cruise = false
	else:
		if speed > engage_speed:
			_auto_cruise = true
	return Mode.CRUISE if _auto_cruise else Mode.HOVER_ASSIST


## True when the pilot asked for direct (rate/cyclic) control rather than an
## assisted mode. The filter uses this to bypass the attitude loop entirely.
func is_manual_policy() -> bool:
	return policy == Policy.MANUAL


func mode_name() -> String:
	return MODE_NAMES.get(mode, "MANUAL")


func policy_name() -> String:
	return POLICY_NAMES[policy] if policy >= 0 and policy < POLICY_NAMES.size() else "AUTO"


## Advances the pilot-selectable policy (bound to a key by the player controller).
func cycle_policy() -> int:
	policy = (policy + 1) % POLICY_NAMES.size()
	_prev_mode = -1 # force a re-capture on the next update
	_auto_cruise = false
	return policy


func reset() -> void:
	mode = Mode.MANUAL
	_prev_mode = Mode.MANUAL
	hold_pitch = 0.0
	hold_roll = 0.0
	cruise_pitch = 0.0
	released_now = false
	entered_mode = false
	_auto_cruise = false
