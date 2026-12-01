# VehicleForceComponent (legacy)
extends Marker3D
class_name MMTForceComponentTEMP

func apply_custom_forces(_state: PhysicsDirectBodyState3D, _dt: float) -> void:
	# This method serves as a virtual placeholder and must be overridden by child classes.
	push_warning("MMTForceComponent: apply_custom_forces() must be overridden!")

## Compatibility with the Drivetrain interface (Duck Typing).
## These methods are expected by other systems and act as stubs here.
func get_feedback_rpm(_upstream_rpm: float, _dt: float) -> float:
	return 0.0

func push_drive_torque(_in_torque: float, _in_inertia: float, _dt: float) -> void:
	pass
