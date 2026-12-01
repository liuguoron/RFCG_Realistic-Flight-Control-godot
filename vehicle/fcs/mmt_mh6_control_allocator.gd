extends RefCounted
class_name MMTMH6ControlAllocator

## MH-6 control allocator (Phase 2, minimal adapter seam).
##
## normalized axis demand  ->  main rotor cyclic pitch / roll
##
## This is the ONLY place where the control law touches MH-6 cyclic units. The
## mapping is intentionally trivial today (a scale by the established cyclic
## authority) so Phase 2 does not change the feel while it replaces the loops;
## a real control-allocation matrix can replace this file later without touching
## the RateController.
##
## Verified sign convention (Godot, MH-6, hull local axes +X right / +Y up /
## -Z nose): positive cyclic pitch tilts the thrust vector forward and, because
## the rotor sits above the CoM, produces a NOSE-DOWN angular acceleration
## (negative angular velocity about +X). Positive cyclic roll produces a
## right-bank acceleration (negative angular velocity about +Z).
## Hence the allocator adds no sign change: the RateController already emits its
## demand in the same "positive = nose-down / right-bank" convention.

## Cyclic pitch actually sent to the rotor.
var cyclic_pitch: float = 0.0
## Cyclic roll actually sent to the rotor.
var cyclic_roll: float = 0.0
## Authority used for this frame (normalized demand 1.0 maps to this).
var authority: float = 0.85


func apply(demand: MMTCFSAxisDemand, cfg) -> void:
	authority = maxf(0.0, float(cfg.max_sas_cyclic))
	cyclic_pitch = clampf(demand.pitch * authority, -authority, authority)
	cyclic_roll = clampf(demand.roll * authority, -authority, authority)


func reset() -> void:
	cyclic_pitch = 0.0
	cyclic_roll = 0.0
