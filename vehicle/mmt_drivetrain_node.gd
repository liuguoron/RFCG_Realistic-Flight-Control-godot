# res://vehicle/mmt_drivetrain_node.gd
extends Node
class_name MMTDrivetrainNodeTEMP

# =============================================================================
# MMT Drivetrain Node Interface
#
# This is the base class for any component in the power flow (e.g., engine,
# transmission, differential). It defines the two-pass simulation protocol.
#
# The simulation works in two passes per physics frame:
# 1. get_feedback_rpm (Bottom-up): Each node calculates its effective RPM
#    based on its children's state and reports it back to the parent node.
# 2. push_drive_torque (Top-down): The engine calculates torque and pushes it
#    down the chain. Each node consumes or transfers this torque to its children.
# =============================================================================

## Pass 1 (Bottom-up): Calculates and returns the equivalent RPM to the upstream node.
## @param upstream_rpm - The current RPM of the upstream node (e.g., engine).
## @param dt - The physics delta time.
func get_feedback_rpm(_upstream_rpm: float, _dt: float) -> float:
	return 0.0

## Pass 2 (Top-down): Receives torque and inertia from upstream and distributes it downstream.
## @param in_torque - The input torque from the upstream node.
## @param in_inertia - The equivalent rotational inertia from the upstream node.
## @param dt - The physics delta time.
func push_drive_torque(_in_torque: float, _in_inertia: float, _dt: float) -> void:
	pass
