extends Node
## Plays the procedural engine sound. Call update() once per rendered frame, after the world has advanced: it reads the
## drivetrain (never writes it), sets the synthesizer targets and tops up an AudioStreamGenerator. Samples run on the audio
## device's own clock, not on the physics step. Without an audio device or a drivetrain the simulation is unaffected.

const Synthesizer = preload("res://Simulation/Presentation/Audio/combustion_synthesizer.gd")
const R1Profile = preload("res://Simulation/Presentation/Audio/profiles/r1_cp4_audio_profile.gd")

const SAMPLE_RATE: int = 48000
## Generator ring size (s). Godot rounds it up to a power of two frames, so the latency is capped by QUEUE_S instead.
const BUFFER_S: float = 0.1
## Audio kept queued ahead of playback (s): it must exceed the longest frame and the driver's largest mix block. It starts
## low for latency and grows by QUEUE_STEP_S after an underrun, up to MAX_QUEUE_S.
const QUEUE_S: float = 0.08
const QUEUE_STEP_S: float = 0.02
const MAX_QUEUE_S: float = 0.16
const CHUNK: int = 256

var synth = Synthesizer.new()
var enabled: bool = true
## Overall gain in [0, MAX_GAIN].
var gain: float = 1.0
const MAX_GAIN: float = 1.25

## False when playback could not be started (update() then only tracks the engine state).
var available: bool = false
## Current queue target (s), see QUEUE_S. Kept across reset().
var queue_s: float = QUEUE_S

var _player: AudioStreamPlayer = null
var _playback = null
var _capacity: int = 0
## Underrun count of the playback at the last check; -1 until something has been queued.
var _skips: int = -1
var _stereo: PackedVector2Array = PackedVector2Array()


func _init() -> void:
	for error in synth.configure(R1Profile.create(), SAMPLE_RATE):
		push_error(error)
	_stereo.resize(CHUNK)


func _ready() -> void:
	var stream: AudioStreamGenerator = AudioStreamGenerator.new()
	stream.mix_rate_mode = AudioStreamGenerator.MIX_RATE_CUSTOM
	stream.mix_rate = SAMPLE_RATE
	stream.buffer_length = BUFFER_S
	_player = AudioStreamPlayer.new()
	_player.stream = stream
	add_child(_player)
	_start()


func _exit_tree() -> void:
	if _player != null:
		_player.stop()
	_playback = null
	available = false


## Deliberate restart (scenario reset): phase 0 and nothing queued.
func reset() -> void:
	synth.reset()
	if _player != null:
		_player.stop()
		_start()


func set_gain(value: float) -> void:
	if is_finite(value):
		gain = clampf(value, 0.0, MAX_GAIN)


## `drivetrain` is a MotorcycleDrivetrain or null. While `paused` the crank is held and the queue drains to silence.
func update(drivetrain, paused: bool = false) -> void:
	apply_engine_state(drivetrain, paused)
	_fill()


## The read-only snapshot of the engine taken by update(), without any playback.
func apply_engine_state(drivetrain, paused: bool = false) -> void:
	synth.gain_target = gain if enabled else 0.0
	if synth.profile == null:
		return
	if paused:
		synth.freeze()
		return
	if drivetrain == null:
		synth.set_engine(0.0, 0.0, false)
		return
	var rpm: float = drivetrain.engine_rpm()
	var intensity: float = synth.profile.combustion_intensity(drivetrain.throttle, rpm, drivetrain.spec.idle_rpm,
		drivetrain.spec.rev_limit_factor(rpm), drivetrain.stalled)
	synth.set_engine(rpm, intensity, not drivetrain.stalled and rpm > 0.0)


func _start() -> void:
	_playback = null
	available = false
	if not _player.is_inside_tree():
		return
	_player.play()
	if _player.playing:
		_playback = _player.get_stream_playback()
	if _playback == null:
		push_warning("engine audio: playback could not be started; the simulation continues without engine sound.")
		return
	_capacity = _playback.get_frames_available()
	_skips = -1
	available = true


func _fill() -> void:
	if not available:
		return
	if _skips >= 0 and _playback.get_skips() > _skips:
		queue_s = minf(queue_s + QUEUE_STEP_S, MAX_QUEUE_S)
	var target: int = int(queue_s * SAMPLE_RATE)
	var room: int = _playback.get_frames_available()
	var queued: int = _capacity - room
	while queued < target and room >= CHUNK:
		var mono: PackedFloat32Array = synth.render(CHUNK)
		for i in CHUNK:
			_stereo[i] = Vector2(mono[i], mono[i])
		_playback.push_buffer(_stereo)
		queued += CHUNK
		room -= CHUNK
	_skips = _playback.get_skips()
