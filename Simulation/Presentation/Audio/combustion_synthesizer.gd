extends RefCounted
## Procedural combustion source: a persistent crank phase, a four-stroke firing scheduler and one pulse per firing event.
## Pure DSP (no scene tree, no audio device, no physics objects); deterministic. Mono, in [-1, 1].
##
## Phase. Each sample the crank advances rpm * 6 / sample_rate degrees. The state is the angle still to go to the next event,
## so an event cannot be missed or repeated at the cycle wrap, and an RPM change never restarts the cycle. An event inside a
## sample interval keeps its sub-sample time (the pulse table is read with a fractional offset).
##
## Pulses. A table of one pulse (enveloped harmonics, zero at both ends, zero mean) is added into a ring buffer at each
## event, scaled by the intensity at that moment. Latching the amplitude per pulse means intensity changes cannot click, and
## pulses already sounding ring out after a stall.

const MAX_RPM: float = 30000.0
## One-pole smoothing time constants (s) of the per-frame targets.
const RPM_SMOOTHING_S: float = 0.015
const INTENSITY_SMOOTHING_S: float = 0.015
const GAIN_SMOOTHING_S: float = 0.02

var profile = null
var sample_rate: float = 48000.0
## Output gain target (>= 0), smoothed per sample. 0 = disabled; the crank keeps turning underneath.
var gain_target: float = 1.0

## Diagnostics.
var event_count: int = 0
var clipped_samples: int = 0
var record_events: bool = false
## With record_events: sample time (fractional) of every spawned event since reset().
var event_times: PackedFloat64Array = PackedFloat64Array()

var _table: PackedFloat64Array = PackedFloat64Array()
var _ring: PackedFloat64Array = PackedFloat64Array()
var _mask: int = 0
var _read: int = 0
var _index: int = 0              # next event in the firing order
var _to_next: float = 0.0        # crank degrees from now to that event
var _positions: PackedFloat64Array = PackedFloat64Array()
var _rpm: float = 0.0
var _rpm_target: float = 0.0
var _intensity: float = 0.0
var _intensity_target: float = 0.0
var _gain: float = 1.0
var _firing: bool = false
var _snap: bool = true
var _samples: int = 0
var _rpm_alpha: float = 1.0
var _intensity_alpha: float = 1.0
var _gain_alpha: float = 1.0
var _out: PackedFloat32Array = PackedFloat32Array()


## Validates and installs a profile; returns the errors (empty = configured).
func configure(p_profile, p_sample_rate: float = 48000.0) -> PackedStringArray:
	if p_profile == null:
		return PackedStringArray(["audio: profile is null"])
	var errors: PackedStringArray = p_profile.validate()
	if not (is_finite(p_sample_rate) and p_sample_rate >= 8000.0):
		errors.append("audio: sample_rate must be >= 8000 Hz")
	if not errors.is_empty():
		return errors
	profile = p_profile
	sample_rate = p_sample_rate
	_positions.clear()
	var angle: float = 0.0
	for interval in profile.firing_intervals_deg:
		_positions.append(angle)
		angle += interval
	_build_table()
	var size: int = 1
	while size < _table.size() + 1:
		size *= 2
	_ring.resize(size)
	_mask = size - 1
	_rpm_alpha = 1.0 - exp(-1.0 / (RPM_SMOOTHING_S * sample_rate))
	_intensity_alpha = 1.0 - exp(-1.0 / (INTENSITY_SMOOTHING_S * sample_rate))
	_gain_alpha = 1.0 - exp(-1.0 / (GAIN_SMOOTHING_S * sample_rate))
	reset()
	return errors


## Deliberate restart of the subsystem: phase 0, silence. The next set_engine() is taken without smoothing.
func reset() -> void:
	_ring.fill(0.0)
	_read = 0
	_index = 0
	_to_next = 0.0
	_rpm = 0.0
	_rpm_target = 0.0
	_intensity = 0.0
	_intensity_target = 0.0
	_gain = gain_target
	_firing = false
	_snap = true
	_samples = 0
	event_count = 0
	clipped_samples = 0
	event_times.clear()


## Targets from the engine: crank speed, event strength and whether new events may fire (false when stalled).
func set_engine(rpm: float, intensity: float, firing: bool) -> void:
	_rpm_target = clampf(rpm, 0.0, MAX_RPM) if is_finite(rpm) else 0.0
	_intensity_target = clampf(intensity, 0.0, 1.0) if is_finite(intensity) else 0.0
	_firing = firing
	if _snap:
		_rpm = _rpm_target
		_intensity = _intensity_target
		_snap = false


## Holds the crank still (simulation paused): no phase advance, sounding pulses ring out. set_engine() resumes.
func freeze() -> void:
	_rpm = 0.0
	_rpm_target = 0.0
	_firing = false
	_snap = true


## Crank angle within the cycle (deg).
func phase_deg() -> float:
	return 0.0 if profile == null else fposmod(_positions[_index] - _to_next, profile.cycle_deg)


## The next `count` samples. The returned array is reused by the next call.
func render(count: int) -> PackedFloat32Array:
	if _out.size() != count:
		_out.resize(count)
	if profile == null:
		_out.fill(0.0)
		return _out
	var length: int = _table.size()
	var gain_goal: float = gain_target if is_finite(gain_target) and gain_target > 0.0 else 0.0
	for n in count:
		_rpm += (_rpm_target - _rpm) * _rpm_alpha
		_intensity += (_intensity_target - _intensity) * _intensity_alpha
		_gain += (gain_goal - _gain) * _gain_alpha
		var step: float = _rpm * 6.0 / sample_rate
		while _to_next < step:
			if _firing:
				var fraction: float = _to_next / step
				var amplitude: float = profile.pulse_level * _intensity * profile.event_amplitudes[_index]
				if amplitude > 0.0:
					# The event happened (1 - fraction) samples before this output sample.
					var age: float = 1.0 - fraction
					for i in length - 1:
						var slot: int = (_read + i) & _mask
						var k: float = float(i) + age
						var k0: int = int(k)
						if k0 >= length - 1:
							break
						_ring[slot] += amplitude * lerpf(_table[k0], _table[k0 + 1], k - float(k0))
					event_count += 1
					if record_events:
						event_times.append(float(_samples) + fraction)
			_to_next += profile.firing_intervals_deg[_index]
			_index = (_index + 1) % _positions.size()
		_to_next -= step
		var value: float = _ring[_read] * _gain
		_ring[_read] = 0.0
		_read = (_read + 1) & _mask
		if absf(value) > 1.0:
			clipped_samples += 1
			value = clampf(value, -1.0, 1.0)
		_out[n] = value
		_samples += 1
	return _out


func _build_table() -> void:
	var length: int = int(ceil(profile.duration_s * sample_rate)) + 1
	_table.resize(length)
	var envelope: PackedFloat64Array = PackedFloat64Array()
	envelope.resize(length)
	var sum: float = 0.0
	var envelope_sum: float = 0.0
	for i in length:
		var t: float = float(i) / sample_rate
		var w: float = 0.0
		if i < length - 1 and t < profile.duration_s:
			w = exp(-t / profile.decay_s)
			if t < profile.attack_s:
				w *= 0.5 - 0.5 * cos(PI * t / profile.attack_s)
			var left: float = profile.duration_s - t
			if left < profile.release_s:
				w *= 0.5 - 0.5 * cos(PI * left / profile.release_s)
		var v: float = 0.0
		for h in profile.harmonic_hz.size():
			v += profile.harmonic_amplitudes[h] * sin(TAU * profile.harmonic_hz[h] * t)
		envelope[i] = w
		_table[i] = w * v
		sum += w * v
		envelope_sum += w
	# Remove the mean in proportion to the envelope: no DC offset, and both ends stay exactly zero.
	var peak: float = 0.0
	for i in length:
		_table[i] -= envelope[i] * sum / maxf(envelope_sum, 1.0e-12)
		peak = maxf(peak, absf(_table[i]))
	if peak > 0.0:
		for i in length:
			_table[i] /= peak
