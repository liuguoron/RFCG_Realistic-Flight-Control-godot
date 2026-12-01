extends RefCounted
class_name MH6AdapterTypes

## Shared vocabulary for the MH-6 read-only adapters (Phase 2A).
##
## The point of this file is honesty about data quality. Every mapped field must
## be able to say WHY it is trustworthy (or not):
##
##   AVAILABLE    - read directly from an existing MH-6 source, semantics match.
##   DERIVED      - computed from real MH-6 values with a documented formula.
##   UNAVAILABLE  - MH-6 has no reliable source; the field keeps its neutral
##                  value and must not be mistaken for a measurement.
##   SEMANTIC_GAP - MH-6 HAS the data, but its meaning does not fit the generic
##                  contract (e.g. an absolute target attitude is not a
##                  normalised stick intent). Never squeeze it in.
##
## Nothing in Phase 2A writes back into MH-6, so these statuses also document the
## boundary that Phase 2B has to close.

enum FieldStatus {
	AVAILABLE,
	DERIVED,
	UNAVAILABLE,
	SEMANTIC_GAP,
}

## What happened on this frame's command mapping.
enum Outcome {
	MAPPED,      ## at least one generic field carries a real pilot intent
	IDLE,        ## sources readable, pilot is doing nothing this frame
	UNSUPPORTED, ## the active input scheme cannot be expressed generically
	INVALID,     ## a required MH-6 reference is missing
}


static func status_name(status: int) -> String:
	match status:
		FieldStatus.AVAILABLE:
			return "AVAILABLE"
		FieldStatus.DERIVED:
			return "DERIVED"
		FieldStatus.UNAVAILABLE:
			return "UNAVAILABLE"
		FieldStatus.SEMANTIC_GAP:
			return "SEMANTIC_GAP"
		_:
			return "UNKNOWN(%d)" % status


static func outcome_name(outcome: int) -> String:
	match outcome:
		Outcome.MAPPED:
			return "MAPPED"
		Outcome.IDLE:
			return "IDLE"
		Outcome.UNSUPPORTED:
			return "UNSUPPORTED"
		Outcome.INVALID:
			return "INVALID"
		_:
			return "UNKNOWN(%d)" % outcome


## Per-frame result of the command adapter: the generic command PLUS the reason
## each field does or does not carry information. The command alone cannot say
## "this zero is a real zero" or "this zero means we cannot express the intent",
## which is exactly the distinction the phase demands.
class CommandMapping extends RefCounted:
	var command: VehicleCommand = VehicleCommand.new()
	var outcome: int = MH6AdapterTypes.Outcome.INVALID
	var reason: String = ""

	var translation_status: int = MH6AdapterTypes.FieldStatus.SEMANTIC_GAP
	var rotation_status: int = MH6AdapterTypes.FieldStatus.SEMANTIC_GAP
	var mode_request_status: int = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	var assists_status: int = MH6AdapterTypes.FieldStatus.UNAVAILABLE
	var precision_status: int = MH6AdapterTypes.FieldStatus.UNAVAILABLE

	## Raw MH-6 values this frame (for logging / debugging only, never a command).
	var source_scheme: int = 0
	var source_pitch_intent: float = 0.0
	var source_roll_intent: float = 0.0
	var source_yaw_intent: float = 0.0
	var source_collective_intent: float = 0.0
	var source_mouse_precision: float = 1.0

	## Mode requests beyond the one that fit into `command.mode_request` this
	## frame. `VehicleCommand` carries a single StringName; when the pilot flips
	## two selectors on the same physics frame the runner-up must not vanish.
	var extra_requests: Array[StringName] = []

	func status_map() -> Dictionary:
		return {
			"translation": MH6AdapterTypes.status_name(translation_status),
			"rotation": MH6AdapterTypes.status_name(rotation_status),
			"mode_request": MH6AdapterTypes.status_name(mode_request_status),
			"assists": MH6AdapterTypes.status_name(assists_status),
			"precision": MH6AdapterTypes.status_name(precision_status),
		}

	func has_gap() -> bool:
		for status: int in [translation_status, rotation_status,
				mode_request_status, assists_status, precision_status]:
			if status == MH6AdapterTypes.FieldStatus.SEMANTIC_GAP \
					or status == MH6AdapterTypes.FieldStatus.UNAVAILABLE:
				return true
		return false

	func describe() -> String:
		return "%s seq=%d reason=%s status=%s" % [
			MH6AdapterTypes.outcome_name(outcome),
			command.sequence,
			reason if not reason.is_empty() else "-",
			str(status_map()),
		]
