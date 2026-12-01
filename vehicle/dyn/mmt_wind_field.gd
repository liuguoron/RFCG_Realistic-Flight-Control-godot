class_name MMTWindField
extends RefCounted

## Environmental wind field (Phase 3, layer 1).
##
## Provides the world-space wind velocity at an arbitrary world position:
##
##     W(x, z, t) = D * base_speed * M(x, z, t)
##
##  D  : horizontal unit direction, from `direction_deg` (0 deg = wind blowing
##       toward -Z, i.e. from the tail to the nose; positive = rotating towards +X).
##  M  : modulation factor in [min_factor, 1], sampled from an optional grayscale
##       texture (black = calm, white = full base speed). The texture only carries
##       the *variation*, the direction and the base strength stay independent.
##
## The texture is read on the CPU (Image, not shader), and the sampled value is
## low-pass filtered in time so a pixel edge never turns into an instant torque
## on the rigid body. Visual effects should sample this same object, so that what
## the player sees and what the physics feels cannot drift apart.

## Wind velocity is zero when false (default), which keeps Phase 2 behaviour exact.
var enabled: bool = false
## Base speed in m/s at the "white" end of the modulation texture.
var base_speed_mps: float = 0.0
## Direction in degrees. 0 = toward -Z, 90 = toward +X, 180 = toward +Z.
var direction_deg: float = 0.0
## Global multiplier applied to the base speed before the texture modulation.
var strength_scale: float = 1.0
## Modulation texture (grayscale). Null = constant full strength.
var modulation_texture: Texture2D = null
## World size (metres) that one full texture tile covers on the XZ plane.
var texture_span_m: float = 400.0
## Scroll speed of the texture, in metres per second along the wind direction.
var texture_scroll_mps: float = 6.0
## Lowest modulation factor, so "black" never fully kills the wind unless wanted.
var min_factor: float = 0.0
## First-order time constant (s) applied to the sampled modulation.
var smoothing_tau: float = 1.0

## Smooth gust layer on top of the steady wind (Phase 3, layer 3).
var gust_enabled: bool = false
## Peak gust amplitude in m/s, added to the steady speed (never below zero).
var gust_speed_mps: float = 0.0
## Gust period in seconds (the slow component; a faster one is derived from it).
var gust_period_s: float = 6.0
## World distance (m) over which the gust phase changes, so it also varies in space.
var gust_spatial_scale_m: float = 60.0

var _image: Image = null
var _image_ready: bool = false
var _mod: float = 1.0

## Advance the texture scroll. Call once per physics frame.
func advance_time(_dt: float) -> void:
	# The scroll is derived from `time_s` directly, so nothing to integrate here.
	pass

## Refresh the cached CPU image after `modulation_texture` changes.
func refresh_texture() -> void:
	_image_ready = false
	_image = null
	if modulation_texture == null:
		return
	_image = modulation_texture.get_image()
	if _image == null:
		return
	if _image.is_compressed():
		_image.decompress()
	_image_ready = _image.get_width() > 0 and _image.get_height() > 0

## World-space wind velocity at `world_pos` at simulation time `time_s`.
func sample(world_pos: Vector3, time_s: float, dt: float = 0.0) -> Vector3:
	if not enabled:
		return Vector3.ZERO

	var speed: float = base_speed_mps * strength_scale
	if absf(speed) < 0.0001:
		return Vector3.ZERO

	var target_mod: float = 1.0
	if _image_ready:
		target_mod = _sample_modulation(world_pos, time_s)
	else:
		target_mod = 1.0

	# Temporal low-pass: a texture step must not become a force step.
	if dt > 0.0 and smoothing_tau > 0.0:
		var alpha: float = 1.0 - exp(-dt / smoothing_tau)
		_mod = lerpf(_mod, target_mod, clampf(alpha, 0.0, 1.0))
	else:
		_mod = target_mod

	if not _image_ready:
		_mod = target_mod

	var rad: float = deg_to_rad(direction_deg)
	var dir: Vector3 = Vector3(sin(rad), 0.0, -cos(rad))
	var total: float = speed * _mod + _gust_at(world_pos, time_s)
	return dir * maxf(total, 0.0)

## Smooth, spatially varying gust: two sines of different periods, phase-shifted by
## position. Never a step, so it can never become an instantaneous torque.
func _gust_at(world_pos: Vector3, time_s: float) -> float:
	if not gust_enabled or gust_speed_mps <= 0.0:
		return 0.0
	var p: float = maxf(gust_period_s, 0.5)
	var s: float = maxf(gust_spatial_scale_m, 1.0)
	var a: float = sin(TAU * (time_s / p + world_pos.x / s))
	var b: float = sin(TAU * (time_s / (p * 0.37) + world_pos.z / (s * 1.7) + 0.31))
	return gust_speed_mps * a * b

## Current modulation factor (after smoothing). Exposed for HUD / CSV.
func get_modulation() -> float:
	return _mod

func _sample_modulation(world_pos: Vector3, time_s: float) -> float:
	var span: float = maxf(texture_span_m, 1.0)
	var offset: float = time_s * texture_scroll_mps
	var u: float = fposmod((world_pos.x + offset) / span, 1.0)
	var v: float = fposmod((world_pos.z + offset) / span, 1.0)

	var w: int = _image.get_width()
	var h: int = _image.get_height()
	var fx: float = u * float(w) - 0.5
	var fy: float = v * float(h) - 0.5
	var x0: int = int(floor(fx))
	var y0: int = int(floor(fy))
	var tx: float = fx - float(x0)
	var ty: float = fy - float(y0)

	var c00: float = _luma(x0, y0, w, h)
	var c10: float = _luma(x0 + 1, y0, w, h)
	var c01: float = _luma(x0, y0 + 1, w, h)
	var c11: float = _luma(x0 + 1, y0 + 1, w, h)

	var top: float = lerpf(c00, c10, tx)
	var bottom: float = lerpf(c01, c11, tx)
	var value: float = lerpf(top, bottom, ty)
	return lerpf(min_factor, 1.0, clampf(value, 0.0, 1.0))

func _luma(x: int, y: int, w: int, h: int) -> float:
	var px: Color = _image.get_pixel(posmod(x, w), posmod(y, h))
	return px.get_luminance()

