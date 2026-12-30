extends RefCounted
## Bounded in-memory session of diagnostic snapshots. Files are written only when export is asked for.

const SAMPLE_STRIDE: int = 6  # 20 Hz at 120 Hz physics
const CAPACITY: int = 1200  # 60 s; the oldest samples are dropped

var recording: bool = false
## Fixed steps per sample; 1 records every physics step (CAPACITY then spans 10 s).
var stride: int = SAMPLE_STRIDE
var samples: Array = []
var meta: Dictionary = {}


func start(p_meta: Dictionary) -> void:
	samples.clear()
	meta = p_meta
	recording = true


func stop() -> void:
	recording = false


func add(snapshot: Dictionary, context: Dictionary) -> void:
	if snapshot.is_empty():
		return
	if samples.size() >= CAPACITY:
		samples.pop_front()
	samples.append({"snapshot": snapshot, "driver_input_context": context})


## JSON has no NaN: non-finite numbers (unavailable values) become null; vectors become arrays.
static func plain(value):
	match typeof(value):
		TYPE_FLOAT:
			return value if is_finite(value) else null
		TYPE_VECTOR3:
			return [plain(value.x), plain(value.y), plain(value.z)]
		TYPE_QUATERNION:
			return [plain(value.x), plain(value.y), plain(value.z), plain(value.w)]
		TYPE_DICTIONARY:
			var out: Dictionary = {}
			for key in value:
				out[key] = plain(value[key])
			return out
		TYPE_ARRAY, TYPE_PACKED_STRING_ARRAY:
			return Array(value).map(func(v): return plain(v))
	return value


static func row(sample: Dictionary) -> Dictionary:
	var s: Dictionary = sample.snapshot
	var com: Vector3 = s.balance.desired_com_displacement
	var c: Dictionary = sample.driver_input_context
	var k: Dictionary = s.balance.contributions
	var m: Dictionary = s.balance.measurements
	return {"time_s": s.time, "state_valid": s.state_valid, "speed_mps": s.measured.forward_speed.value,
		"roll_rad": s.measured.roll.value, "lat_accel_left_mps2": s.balance.measurements.lateral_accel_left,
		"decel_mps2": s.balance.measurements.decel, "com_x_m": com.x, "com_z_m": com.z, "brace": s.bracing.total_demand,
		"trunk": s.bracing.trunk_demand, "hip": s.bracing.hip_demand, "leg": s.bracing.leg_support_demand,
		"arm": s.bracing.arm_support_demand, "tuck": s.posture.tuck, "crouch": s.posture.crouch, "stand": s.posture.stand,
		"environment": s.environment.status, "standing_readiness": s.event_readiness.standing_readiness,
		"event_identity": s.event_readiness.event_identity, "time_to_event_s": s.event_readiness.time_to_event,
		"support_valid": s.load.support_valid, "input_throttle": c.get("throttle", ""), "input_brake": c.get("brake", ""),
		"input_steering": c.get("steering_command", ""), "lat_trend_mps3": k.lateral_trend,
		"trend_contribution_mps2": k.trend_contribution, "effective_lateral_mps2": k.effective_lateral,
		"target_from_measured_x_m": k.target_from_measured_x, "target_x_m": k.target_x, "roll_rate_rps": m.roll_rate,
		"turn_rate_rps": m.turn_rate, "steering_rad": m.steering_angle, "steering_rate_rps": m.steering_rate,
		"long_accel_forward_mps2": m.long_accel_forward, "longitudinal_load_mps2": s.load.longitudinal}


## Writes <base>.json (everything) and <base>.csv (main signals). Returns the two paths, or [] on failure.
func export(base: String) -> Array:
	var json := FileAccess.open(base + ".json", FileAccess.WRITE)
	var csv := FileAccess.open(base + ".csv", FileAccess.WRITE)
	if json == null or csv == null or samples.is_empty():
		return []
	json.store_string(JSON.stringify({"context": plain(meta), "samples": plain(samples)}))
	csv.store_line("# " + JSON.stringify(plain(meta)))
	csv.store_csv_line(PackedStringArray(row(samples[0]).keys()))
	for sample in samples:
		csv.store_csv_line(PackedStringArray(row(sample).values().map(func(v): return str(v))))
	return [base + ".json", base + ".csv"]
