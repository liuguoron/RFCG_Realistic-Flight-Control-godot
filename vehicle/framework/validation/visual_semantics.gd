extends RefCounted
class_name VisualSemantics

## The ONE list of visual semantics a vehicle may bind to.
##
## Why it is centralised (Phase 1.1.1): the vocabulary used to live only in the
## markdown documents, so `visual_rig_map.gd` happily accepted any made-up name
## and every model chose its own spelling (`rotor.main`, `MainRotorSpin`,
## `rotor_main_spin`). A typo then produced a silently unanimated part. Here the
## list is code, so the map and the validator can both refuse an unknown name and
## say which one it was.
##
## Rules that come with the list:
##   * a semantic is a lowercase dotted path, segments separated by '.';
##   * `thruster.<n>.output` is the only indexed form (n >= 0, no padding);
##   * a semantic names a THING in the model, never a mechanic: `rotor.main.spin`
##     (this thing turns) not `main_rotor_collective` (how much lift to make).
##
## Adding a semantic here is a contract change: update
## docs/vehicle_framework/MODULE_COMPATIBILITY_MATRIX_V1.md and the Blender
## convention in the same commit.

const ROTOR_MAIN_SPIN := &"rotor.main.spin"
const ROTOR_TAIL_SPIN := &"rotor.tail.spin"

const SURFACES_ELEVATOR := &"surfaces.elevator"
const SURFACES_AILERON_LEFT := &"surfaces.aileron_left"
const SURFACES_AILERON_RIGHT := &"surfaces.aileron_right"
const SURFACES_RUDDER := &"surfaces.rudder"

const THRUSTER_MAIN_OUTPUT := &"thruster.main.output"

const ANCHOR_CAMERA_TARGET := &"anchor.camera_target"
const ANCHOR_SEAT := &"anchor.seat"
const ANCHOR_WEAPON_MOUNT := &"anchor.weapon_mount"
const ANCHOR_EXHAUST := &"anchor.exhaust"
const ANCHOR_ROTOR_HUB_MAIN := &"anchor.rotor_hub_main"
const ANCHOR_ROTOR_HUB_TAIL := &"anchor.rotor_hub_tail"
const ANCHOR_LANDING_GEAR := &"anchor.landing_gear"

const KIND_ROTOR := &"rotor"
const KIND_SURFACES := &"surfaces"
const KIND_THRUSTER := &"thruster"
const KIND_ANCHOR := &"anchor"

const ALL := [
	ROTOR_MAIN_SPIN,
	ROTOR_TAIL_SPIN,
	SURFACES_ELEVATOR,
	SURFACES_AILERON_LEFT,
	SURFACES_AILERON_RIGHT,
	SURFACES_RUDDER,
	THRUSTER_MAIN_OUTPUT,
	ANCHOR_CAMERA_TARGET,
	ANCHOR_SEAT,
	ANCHOR_WEAPON_MOUNT,
	ANCHOR_EXHAUST,
	ANCHOR_ROTOR_HUB_MAIN,
	ANCHOR_ROTOR_HUB_TAIL,
	ANCHOR_LANDING_GEAR,
]

## Prefix of the only indexed family, e.g. "thruster.3.output".
const THRUSTER_PREFIX := "thruster."


static func is_known(semantic: StringName) -> bool:
	if validate_semantic(semantic).is_empty():
		return true
	return false


## Returns "" when the name is legal, otherwise the reason it is not.
static func validate_semantic(semantic: StringName) -> String:
	var text := String(semantic)
	if text.is_empty():
		return "empty semantic name"
	if ALL.has(semantic):
		return ""
	if is_indexed_thruster(text):
		return ""
	if text.begins_with(String(THRUSTER_PREFIX)):
		return "'%s' must be 'thruster.<n>.output' (whole number, no padding)" % text
	return "unknown visual semantic '%s'" % text


## "thruster.<n>.output" with n a non-negative integer.
static func is_indexed_thruster(text: String) -> bool:
	if not text.begins_with(THRUSTER_PREFIX) or not text.ends_with(".output"):
		return false
	var middle := text.substr(THRUSTER_PREFIX.length(),
			text.length() - THRUSTER_PREFIX.length() - ".output".length())
	if middle.is_empty() or middle.begins_with("0") and middle.length() > 1:
		return false
	for i: int in middle.length():
		if not middle[i].is_valid_int():
			return false
	return true


## Coarse family of a legal semantic: rotor / surfaces / thruster / anchor.
static func kind_of(semantic: StringName) -> StringName:
	var text := String(semantic)
	if text.begins_with("rotor."):
		return KIND_ROTOR
	if text.begins_with("surfaces."):
		return KIND_SURFACES
	if text.begins_with(THRUSTER_PREFIX):
		return KIND_THRUSTER
	if text.begins_with("anchor."):
		return KIND_ANCHOR
	return &""


static func name_of_list() -> String:
	var out: PackedStringArray = []
	for item: StringName in ALL:
		out.append(String(item))
	out.append("thruster.<n>.output")
	return ", ".join(out)
