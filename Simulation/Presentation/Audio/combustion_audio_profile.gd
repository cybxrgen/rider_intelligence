extends RefCounted
## Acoustic description of an engine for CombustionSynthesizer: firing schedule, pulse shape and the read-only loudness model.
## Presentation data only: nothing here is read by the physics, and it is independent of MotorcycleDrivetrainSpec.

const SUM_TOLERANCE_DEG: float = 1.0e-6

var cylinder_count: int = 4
## Crank angle of one complete engine cycle (four-stroke: 720 deg).
var cycle_deg: float = 720.0
## Crank angle from each firing event to the next, in firing order; one entry per cylinder, summing to cycle_deg.
var firing_intervals_deg: PackedFloat64Array = PackedFloat64Array([180.0, 180.0, 180.0, 180.0])
## Relative strength of each event, same order.
var event_amplitudes: PackedFloat64Array = PackedFloat64Array([1.0, 1.0, 1.0, 1.0])

## ---- Pulse shape (times in seconds, fixed in time, not in crank angle) ----
var attack_s: float = 0.0012
var decay_s: float = 0.0035        # exponential time constant
var duration_s: float = 0.016      # the pulse is exactly zero from here on
var release_s: float = 0.003       # raised-cosine fade at the end of the pulse
var harmonic_hz: PackedFloat64Array = PackedFloat64Array([95.0, 190.0, 285.0, 475.0])
var harmonic_amplitudes: PackedFloat64Array = PackedFloat64Array([1.0, 0.6, 0.35, 0.18])
## Output level of one full-intensity pulse (pulses overlap; this leaves headroom below 1.0).
var pulse_level: float = 0.7

## ---- Loudness model (all in [0, 1]) ----
var idle_intensity: float = 0.35      # closed throttle near idle
var overrun_intensity: float = 0.12   # closed throttle well above idle (deceleration)
var overrun_start_ratio: float = 1.1  # x idle rpm: the idle level starts to fall
var overrun_full_ratio: float = 2.0   # x idle rpm: the overrun level is reached
var throttle_exponent: float = 0.8


func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	if cylinder_count < 1:
		errors.append("audio profile: cylinder_count must be >= 1")
	if not (is_finite(cycle_deg) and cycle_deg > 0.0):
		errors.append("audio profile: cycle_deg must be finite and > 0")
	if firing_intervals_deg.size() != cylinder_count or event_amplitudes.size() != cylinder_count:
		errors.append("audio profile: need one firing interval and one amplitude per cylinder")
	var sum: float = 0.0
	for v in firing_intervals_deg:
		if not (is_finite(v) and v > 0.0):
			errors.append("audio profile: firing intervals must be finite and > 0")
		sum += v
	if not absf(sum - cycle_deg) <= SUM_TOLERANCE_DEG:
		errors.append("audio profile: firing intervals sum to %s, not %s" % [sum, cycle_deg])
	for a in event_amplitudes:
		if not (is_finite(a) and a >= 0.0):
			errors.append("audio profile: event amplitudes must be finite and >= 0")
	if not (is_finite(attack_s) and is_finite(decay_s) and is_finite(duration_s) and is_finite(release_s) \
			and attack_s > 0.0 and decay_s > 0.0 and release_s > 0.0 and duration_s >= attack_s + release_s and duration_s <= 0.25):
		errors.append("audio profile: need attack, decay, release > 0 and attack + release <= duration <= 0.25 s")
	if harmonic_hz.is_empty() or harmonic_hz.size() != harmonic_amplitudes.size():
		errors.append("audio profile: harmonics need matching, non-empty frequency and amplitude lists")
	for k in mini(harmonic_hz.size(), harmonic_amplitudes.size()):
		if not (is_finite(harmonic_hz[k]) and harmonic_hz[k] > 0.0 and is_finite(harmonic_amplitudes[k])):
			errors.append("audio profile: harmonic %d is invalid" % k)
	for v in [pulse_level, idle_intensity, overrun_intensity]:
		if not (is_finite(v) and v >= 0.0 and v <= 1.0):
			errors.append("audio profile: levels must be in [0, 1]")
	if not (is_finite(throttle_exponent) and throttle_exponent > 0.0 and overrun_start_ratio > 0.0 and overrun_full_ratio > overrun_start_ratio):
		errors.append("audio profile: invalid loudness curve")
	return errors


## Strength of a combustion event from read-only engine signals. Net crank torque is deliberately not used: at idle it
## hovers around zero and would silence a running engine. `limiter_factor` is MotorcycleDrivetrainSpec.rev_limit_factor().
func combustion_intensity(throttle: float, rpm: float, idle_rpm: float, limiter_factor: float, stalled: bool) -> float:
	if stalled or not (is_finite(rpm) and rpm > 0.0):
		return 0.0
	var ratio: float = rpm / maxf(idle_rpm, 1.0)
	var closed: float = lerpf(idle_intensity, overrun_intensity, smoothstep(overrun_start_ratio, overrun_full_ratio, ratio))
	var open: float = pow(clampf(throttle, 0.0, 1.0), throttle_exponent)
	return clampf((closed + (1.0 - closed) * open) * limiter_factor, 0.0, 1.0)
