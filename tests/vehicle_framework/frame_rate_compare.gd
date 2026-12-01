extends SceneTree

## Phase 1A — frame-rate robustness probe (task book §4.5).
##
## Runs one golden trajectory at a chosen PHYSICS tick rate and prints a small
## set of behaviour metrics. The trajectory itself is defined in seconds (see
## golden_runner.gd), so the aircraft receives the same physical hand motion at
## every rate - only the integration step changes.
##
## This is deliberately NOT a bit-exactness test: the requirement is that the
## physical response does not change materially, that no frame-rate-specific
## overshoot appears, and that attitude/rate responses stay inside a band.
##
## Usage:
##   -s res://tests/vehicle_framework/frame_rate_compare.gd -- test=attitude_step rate=30
##
## Follow with `--fixed-fps <rate>` so the render frame and the physics tick are
## locked 1:1 and the wall-clock duration of the run equals the physical time.

const Runner := preload("res://tests/vehicle_framework/golden/golden_runner.gd")

var _runner: RefCounted
var _test := "attitude_step"
var _rate := 60
var _samples: Array = []


func _initialize() -> void:
	for a: String in OS.get_cmdline_user_args():
		if a.begins_with("test="):
			_test = a.trim_prefix("test=")
		elif a.begins_with("rate="):
			_rate = int(a.trim_prefix("rate="))

	Engine.physics_ticks_per_second = _rate
	_runner = Runner.new()
	_runner.call("configure", _test, float(_rate))
	if not bool(_runner.call("known_test")):
		print("RATE_COMPARE FAIL unknown test '%s'" % _test)
		quit(2)
		return
	var lvl: Node = _runner.call("create_level")
	root.add_child(lvl)
	var guard := create_timer(600.0)
	guard.timeout.connect(func() -> void:
		print("RATE_COMPARE TIMEOUT rate=%d test=%s" % [_rate, _test])
		quit(3))


func _physics_process(_delta: float) -> bool:
	if _runner == null:
		return false
	var s: Dictionary = _runner.call("step")
	if not s.is_empty():
		_samples.append(s)
	if bool(_runner.call("is_finished")):
		_report()
		return true
	return false


func _report() -> void:
	if bool(_runner.get("failed")):
		print("RATE_COMPARE FAIL rate=%d test=%s reason=%s" % [_rate, _test, str(_runner.get("fail_reason"))])
		quit(1)
		return
	if _samples.is_empty():
		print("RATE_COMPARE FAIL rate=%d test=%s no samples" % [_rate, _test])
		quit(1)
		return

	var final: Dictionary = _samples[_samples.size() - 1]
	var settled_alt: float = float(_samples[0]["alt"])
	var settle_frames: int = int(_runner.get("settled_frame"))
	# The runner already reports the latency RELATIVE to the reverse start,
	# in frames; do not subtract an absolute frame index from it.
	var rev_lat: int = int(_runner.get("reverse_first_motion_frame"))
	# Collective-path metrics matter for hover_direct, where a scripted pilot
	# closes the loop on altitude: the lever must not drift between rates.
	var col_min := 1.0
	var col_max := 0.0
	for s: Dictionary in _samples:
		col_min = minf(col_min, float(s["col_cmd"]))
		col_max = maxf(col_max, float(s["col_cmd"]))
	print("RATE_COMPARE rate=%d test=%s ticks=%d dt=%.6f settled_alt=%.4f final_alt=%.4f final_pitch=%.4f final_yaw=%.4f peak_pitch=%.4f peak_pitch_rate=%.4f peak_yaw_rate=%.5f settle_frame=%d settle_s=%.4f reverse_latency=%d reverse_latency_s=%.4f max_sink=%.4f final_vvy=%.4f final_rpm=%.1f col_min=%.4f col_max=%.4f col_span=%.4f" % [
		_rate, _test, Engine.physics_ticks_per_second,
		1.0 / float(_rate), settled_alt, float(final["alt"]), float(final["pitch"]), float(final["yaw"]),
		float(_runner.get("peak_pitch_deg")), float(_runner.get("peak_pitch_rate_deg")),
		float(_runner.get("peak_yaw_rate")), settle_frames,
		float(settle_frames) / float(_rate), rev_lat, float(rev_lat) / float(_rate),
		float(_runner.get("max_sink")), float(final["vvy"]), float(final["main_rpm"]),
		col_min, col_max, col_max - col_min])
	quit(0)
