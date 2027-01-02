extends RefCounted
## Yamaha R1 crossplane (CP4) inline four: uneven firing 270-180-90-180 deg. Pulse and loudness values are the profile defaults
## (chosen by design, not measured from a motorcycle).

const Profile = preload("res://Simulation/Presentation/Audio/combustion_audio_profile.gd")


static func create():
	var p = Profile.new()
	p.cylinder_count = 4
	p.firing_intervals_deg = PackedFloat64Array([270.0, 180.0, 90.0, 180.0])
	return p
