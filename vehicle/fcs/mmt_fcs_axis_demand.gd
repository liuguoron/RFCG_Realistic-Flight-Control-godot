extends RefCounted
class_name MMTCFSAxisDemand

## AxisDemand (Phase 2) - the seam between control law and airframe.
##
## Carries the normalized cyclic demand for the two rotating-wing axes only.
## It deliberately knows nothing about nodes, rotors or physical units:
## the allocator (MMTMH6ControlAllocator) is the only place that turns these
## numbers into MH-6 cyclic pitch/roll. A future coaxial/multirotor adapter can
## consume the very same struct.
##
## Sign convention (must match the allocator):
##   pitch > 0  = nose-down demand  (positive cyclic pitch on the MH-6)
##   roll  > 0  = right-bank demand (positive cyclic roll  on the MH-6)
## Neither component is a torque: it is a normalized [-1, +1] axis demand until
## the allocator scales it by the airframe's cyclic authority.

var pitch: float = 0.0
var roll: float = 0.0

## True when the controller wanted more than the output limit allowed.
var pitch_saturated: bool = false
var roll_saturated: bool = false


func set_axes(p: float, r: float) -> void:
	pitch = p
	roll = r


func set_saturation(p_sat: bool, r_sat: bool) -> void:
	pitch_saturated = p_sat
	roll_saturated = r_sat


func clear() -> void:
	pitch = 0.0
	roll = 0.0
	pitch_saturated = false
	roll_saturated = false
