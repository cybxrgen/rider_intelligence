extends MeshInstance3D
## Visual-only reference floor (no physics, no body): an "infinite-looking" grid on the plane y = 0. A large flat quad (SIZE metres) whose
## shader draws world-space lines (minor every 1 m, major every 10 m, the X axis z = 0 in red and the Z axis x = 0 in blue), anti-aliased
## with screen-space derivatives, fading into the background colour between FADE_START and FADE_END metres from the camera, so the
## edge of the quad is never seen. The physical ground plane is unchanged (it is unbounded); this only draws it.

const SIZE: float = 4000.0
const FADE_START: float = 60.0
const FADE_END: float = 220.0

const SHADER_CODE: String = """
shader_type spatial;
render_mode unshaded, cull_disabled;
uniform vec3 base_color : source_color = vec3(0.2, 0.22, 0.25);
uniform vec3 line_color : source_color = vec3(0.55, 0.6, 0.68);
uniform vec3 background_color : source_color = vec3(0.12, 0.13, 0.16);
uniform float fade_start = 60.0;
uniform float fade_end = 220.0;
varying vec3 world_pos;

void vertex() {
	world_pos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

// 1 on a grid line of spacing s, 0 between lines; ~1 pixel wide; vanishes when lines get denser than ~2 pixels.
float grid_line(vec2 p, float s) {
	vec2 c = p / s;
	vec2 fw = max(fwidth(c), vec2(1e-6));
	vec2 g = abs(fract(c - 0.5) - 0.5) / fw;
	float line = 1.0 - min(min(g.x, g.y), 1.0);
	return line * (1.0 - smoothstep(0.25, 0.5, max(fw.x, fw.y)));
}

float axis_line(float coordinate) {
	return 1.0 - min(abs(coordinate) / max(fwidth(coordinate), 1e-6), 1.0);
}

void fragment() {
	vec2 p = world_pos.xz;
	vec3 col = base_color;
	col = mix(col, line_color, 0.30 * grid_line(p, 1.0));
	col = mix(col, line_color, 0.65 * grid_line(p, 10.0));
	col = mix(col, vec3(0.9, 0.25, 0.25), 0.9 * axis_line(p.y));
	col = mix(col, vec3(0.3, 0.45, 0.95), 0.9 * axis_line(p.x));
	float d = length(p - CAMERA_POSITION_WORLD.xz);
	ALBEDO = mix(background_color, col, 1.0 - smoothstep(fade_start, fade_end, d));
}
"""


func _init() -> void:
	var plane: PlaneMesh = PlaneMesh.new()
	plane.size = Vector2(SIZE, SIZE)
	mesh = plane
	var shader: Shader = Shader.new()
	shader.code = SHADER_CODE
	var material: ShaderMaterial = ShaderMaterial.new()
	material.shader = shader
	material.set_shader_parameter("fade_start", FADE_START)
	material.set_shader_parameter("fade_end", FADE_END)
	material_override = material
	cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
