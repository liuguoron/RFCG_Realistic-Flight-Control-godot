extends Resource
class_name CameraProfile

## Third person camera parameters for one vehicle.
##
## Values mirror the shipped V1 camera upgrade (misc/orbit_camera.gd defaults
## after the free-look work: 18 degree elevation, 8 m distance, smooth position
## follow), so a vehicle created through this framework can drive the same
## camera behaviour without a second implementation.

## Spring arm length in metres.
@export var distance: float = 8.0
## Camera elevation above the vehicle, degrees.
@export var elevation_deg: float = 18.0
## Position follow smoothing, 1/s.
@export var position_follow_speed: float = 10.0
## Heading follow rate behind the nose, 1/s.
@export var heading_follow_speed: float = 6.0
## Free look vertical clamp, degrees.
@export var free_look_pitch_min_deg: float = -80.0
@export var free_look_pitch_max_deg: float = 80.0


func validate_profile() -> Array[Dictionary]:
	var problems: Array[Dictionary] = []
	if distance <= 0.0:
		problems.append(_problem("CAM_DISTANCE_NON_POSITIVE", "%.2f" % distance))
	if free_look_pitch_min_deg >= free_look_pitch_max_deg:
		problems.append(_problem("CAM_PITCH_RANGE",
				"min %.1f >= max %.1f" % [free_look_pitch_min_deg, free_look_pitch_max_deg]))
	if elevation_deg < -89.0 or elevation_deg > 89.0:
		problems.append(_problem("CAM_ELEVATION_RANGE", "%.1f" % elevation_deg))
	return problems


func _problem(code: String, message: String) -> Dictionary:
	return {"severity": "ERROR", "code": code, "subject": "camera_profile", "message": message}
