extends RefCounted
class_name MMTCFSAltitudeController

## AltitudeController (Phase 1) - radar sensing + collective / vertical speed.
##
## Three-state machine, unchanged in behaviour from the legacy filter:
##   MANUAL_OVERRIDE  : the pilot's collective input always wins, no takeover.
##   ARRESTING_VELOCITY : stick released but still moving vertically - brake.
##   ALT_HOLD         : hold the altitude captured when the vertical motion died.
##
## The impact-threat number is computed and reported to the HUD only; control
## authority stays with the pilot (the old automatic landing takeover was
## removed on request).
##
## The radar raycast lives here because it is the altitude controller's sensor
## and nothing else consumes it (the filter only mirrors it for the HUD).

enum AltMode {
	MANUAL_OVERRIDE,
	ARRESTING_VELOCITY,
	ALT_HOLD,
}

var mode: int = AltMode.ALT_HOLD
## Altitude the ALT_HOLD loop is holding.
var target_alt: float = 0.0
## Human-readable state for the HUD.
var status: String = ""
## Collective output in [0, 1].
var collective: float = 0.0
## Impact threat ratio (> 1 = the required deceleration exceeds the airframe).
var impact_threat: float = 0.0


## Casts the radar ray and stores the result in the frame.
func sense_ground(f: MMTCFSFrame, cfg) -> void:
	var start_pos: Vector3 = f.state.position if f.state != null else Vector3.ZERO
	f.radar_start = start_pos
	if f.ext == null or f.ext.space_state == null:
		# No sensor this frame: report "no hit" with the geometric estimate, the
		# same fallback the legacy code used when the ray missed.
		f.radar_alt = maxf(f.current_alt - cfg.radar_offset, 0.0)
		f.radar_end = start_pos + Vector3.DOWN * cfg.radar_ray_length
		f.radar_hit = false
		return
	var query := PhysicsRayQueryParameters3D.create(
		start_pos,
		start_pos + Vector3.DOWN * cfg.radar_ray_length,
		1, # Default collision layer
		[f.ext.body_rid] # Exclude the helicopter itself
	)
	var result: Dictionary = f.ext.space_state.intersect_ray(query)
	if not result.is_empty():
		f.radar_alt = maxf(start_pos.y - (result["position"] as Vector3).y - cfg.radar_offset, 0.0)
		f.radar_end = result["position"]
		f.radar_hit = true
	else:
		f.radar_alt = maxf(f.current_alt - cfg.radar_offset, 0.0)
		f.radar_end = start_pos + Vector3.DOWN * cfg.radar_ray_length
		f.radar_hit = false


func compute(f: MMTCFSFrame, cfg) -> void:
	if not cfg.enable_altitude_hold:
		_manual_collective(f, cfg, true)
		return

	# --- State transitions ---------------------------------------------------
	# Pilot authority: collective input always wins, there is no automatic takeover.
	if absf(f.raw_col) > 0.05:
		mode = AltMode.MANUAL_OVERRIDE
	elif mode == AltMode.MANUAL_OVERRIDE:
		if absf(f.current_vy) > 1.5:
			mode = AltMode.ARRESTING_VELOCITY
		else:
			mode = AltMode.ALT_HOLD
			target_alt = f.current_alt

	match mode:
		AltMode.MANUAL_OVERRIDE:
			target_alt = f.current_alt
			if f.raw_col > 0.0:
				status = "MANUAL CLIMB"
				collective = move_toward(collective, 1.0, cfg.col_spool_up_speed * f.raw_col * f.dt)
				impact_threat = 0.0
			else:
				status = "MANUAL DESCENT"
				collective = move_toward(collective, 0.0, cfg.col_spool_down_speed * absf(f.raw_col) * f.dt)
				_update_impact_threat(f, cfg)

		AltMode.ARRESTING_VELOCITY:
			target_alt = f.current_alt
			status = "ARRESTING VERTICAL VEL"
			impact_threat = 0.0
			var vy_err: float = 0.0 - f.current_vy
			collective = clampf(cfg.hover_base_collective + (vy_err * cfg.alt_vel_p_gain), 0.0, 1.0)
			if absf(f.current_vy) < 0.5:
				mode = AltMode.ALT_HOLD
				target_alt = f.current_alt

		AltMode.ALT_HOLD:
			impact_threat = 0.0
			var dynamic_target_alt: float = target_alt
			if f.is_flaring:
				dynamic_target_alt = target_alt + (cfg.flare_safety_alt * f.flare_blend)
				status = "AUTO-FLARE"

			var alt_err: float = dynamic_target_alt - f.current_alt
			var optimal_speed: float = sqrt(2.0 * cfg.braking_aggression * absf(alt_err))
			var target_vy: float = minf(optimal_speed, cfg.max_climb_rate) if alt_err > 0.0 else maxf(-optimal_speed, -cfg.max_descent_rate)
			var base_col: float = cfg.hover_base_collective

			if f.current_vy < -4.0 and target_vy > f.current_vy:
				base_col += 0.3

			# Ground suction only engages after the flare is complete.
			if cfg.ground_suction and f.radar_alt < 1.0 and not f.is_flaring:
				if f.current_vy > -cfg.safe_touchdown_vel:
					base_col = 0.0
					status = "GROUND EFFECT LOCK"
				else:
					status = "GROUND CUSHION"
			else:
				if not f.is_flaring:
					status = "ALTITUDE HOLD"

			var vy_err: float = target_vy - f.current_vy
			collective = clampf(base_col + (vy_err * cfg.alt_vel_p_gain) - (f.current_vy * cfg.alt_vel_d_gain), 0.0, 1.0)


func _manual_collective(f: MMTCFSFrame, cfg, _direct: bool) -> void:
	status = "MANUAL COLLECTIVE"
	target_alt = f.current_alt
	if f.raw_col > 0.0:
		collective = move_toward(collective, 1.0, cfg.col_spool_up_speed * f.raw_col * f.dt)
	elif f.raw_col < 0.0:
		collective = move_toward(collective, 0.0, cfg.col_spool_down_speed * absf(f.raw_col) * f.dt)


## Crash threat assessment: how hard the aircraft would have to brake to reach the
## ground at safe_touchdown_vel. HUD warning only.
func _update_impact_threat(f: MMTCFSFrame, cfg) -> void:
	var g: float = float(ProjectSettings.get_setting("physics/3d/default_gravity"))
	var max_decel: float = (cfg.max_braking_g - 1.0) * g
	if f.current_vy < -0.5 and f.radar_alt > 0.1 and max_decel > 0.1:
		var required_decel: float = (f.current_vy * f.current_vy - cfg.safe_touchdown_vel * cfg.safe_touchdown_vel) / (2.0 * f.radar_alt)
		impact_threat = clampf(required_decel / max_decel, 0.0, 2.0)
		if impact_threat > cfg.recovery_threat_threshold:
			status = "MANUAL DESCENT (IMPACT THREAT)"
	else:
		impact_threat = 0.0


func reset() -> void:
	mode = AltMode.ALT_HOLD
	target_alt = 0.0
	status = ""
	collective = 0.0
	impact_threat = 0.0
