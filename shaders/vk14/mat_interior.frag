#version 460 core
#define STAGE_FRAGMENT 1
#include "common.glsl"
layout(location = 0) in vec3 f_normal;
layout(location = 2) in vec2 f_coord;
layout(location = 3) in vec4 f_pos;
layout(location = 8) in mat3 f_tbn;
layout(location = 4) in vec4 f_clip_pos;
layout(location = 5) in vec4 f_clip_future_pos;
layout(location = 6) in vec3 TangentFragPos;

#pragma param(color, 0, 0, 4, diffuse)
#pragma param(diffuse, 1, 0, 1, diffuse)
#pragma param(specular, 1, 1, 1, specular)
#pragma param(reflection, 1, 2, 1, zero)
#pragma param(glossiness, 1, 3, 1, glossiness)
// rooms side by side in the texture (0: one), the depth of a room in widths of the window (0: 1.11, the rooms 3.6 m wide and
// 4 m deep), the share of the rooms with the light off at night (0: none)
#pragma param(rooms, 2, 0, 1, zero)
#pragma param(depth, 2, 1, 1, zero)
#pragma param(unlit, 2, 2, 1, zero)

#pragma texture(diffuse, 0, sRGB_A)
layout(set = MATERIAL_SET, binding = MATERIAL_TEXTURE_FIRST + 0) uniform sampler2D diffuse;

layout(location = 0) out vec4 out_color;
#ifdef NO_MOTION_OUTPUT
// a pass without the velocity target: the writes go nowhere
vec4 out_motion;
#else
layout(location = 1) out vec4 out_motion;
#endif

#include "light_common.glsl"
#include "apply_fog.glsl"
#include "tonemapping.glsl"

// a room behind the glass (interior mapping). each window (a square of 0..1 of the texture coordinates; a face with them running
// on, as 0..4, is that many windows side by side) looks into a box: the walls at its sides, the floor, the ceiling and the back
// wall. the texture holds a picture of each room taken from the middle of the window, as far in front of it as the room is deep,
// so the window fills the picture and the back wall half of it: a point of the box is where the picture shows it, scaled by
// 1 / (1 + its depth). one look into the texture, as a plain surface takes

float interior_hash(vec3 p)
{
	p = fract(p * vec3(0.1031, 0.1030, 0.0973));
	p += dot(p, p.yxz + 33.33);
	return fract((p.x + p.y) * p.z);
}

void main()
{
	// the metres the texture coordinates run over in the plane of the face (tangent space), and back
	mat2 metres = mat2(dFdx(TangentFragPos.xy), dFdy(TangentFragPos.xy));
	mat2 coords = mat2(dFdx(f_coord), dFdy(f_coord));
	float det = determinant(metres);
	mat2 perunit = (abs(determinant(coords)) > 1e-12) ? metres * inverse(coords) : mat2(1.0);
	mat2 permetre = (abs(det) > 1e-12) ? coords * inverse(metres) : mat2(1.0);
	float width = max(length(perunit[0]), 1e-4);

	// the window this fragment is in, and the room behind it
	vec2 window = floor(f_coord);
	vec2 local = f_coord - window;
	vec3 middle = f_pos.xyz - f_tbn * vec3(perunit * (local - 0.5), 0.0);
	vec3 place = camera_hi.xyz + camera_lo.xyz + mat3(inv_view) * middle;
	float pick = interior_hash(floor(place * 2.0) + vec3(window, 0.0));
	float rooms = max(param[2].x, 1.0);
	float depth = (param[2].y > 0.0) ? param[2].y : 1.11;

	// the ray from the eye through the glass, in the box: x and y -1..1 across the window, z 0..1 from the glass to the back wall
	vec3 ray = normalize(TangentFragPos);
	vec3 dir = vec3(2.0 * (permetre * ray.xy), max(-ray.z, 1e-4) / (depth * width));
	vec3 start = vec3(local * 2.0 - 1.0, 0.0);
	dir.xy = mix(dir.xy, vec2(1e-6), lessThan(abs(dir.xy), vec2(1e-6)));
	vec2 sides = (sign(dir.xy) - start.xy) / dir.xy;
	float t = min(min(sides.x, sides.y), 1.0 / dir.z);
	vec3 hit = start + dir * t;
	vec2 view = 0.5 + 0.5 * hit.xy / (1.0 + clamp(hit.z, 0.0, 1.0));
	// half of the rooms the other way round
	if (fract(pick * 7.13) > 0.5)
		view.x = 1.0 - view.x;
	float room = min(floor(pick * rooms), rooms - 1.0);
	vec2 coord = vec2((room + clamp(view.x, 0.0, 1.0)) / rooms, clamp(view.y, 0.0, 1.0));
	vec2 scale = vec2(1.0 / rooms, 1.0);
	vec4 tex_color = textureGrad(diffuse, coord, dFdx(f_coord) * scale, dFdy(f_coord) * scale);

	// the lights of the rooms a little different, some of them off at night
	tex_color.rgb *= 0.85 + 0.3 * fract(pick * 13.7);
	if (fract(pick * 31.9) < param[2].z)
		tex_color.rgb *= mix(1.0, 0.12, clamp(emission, 0.0, 1.0));

	vec3 fragcolor = ambient;
	vec3 fragnormal = normalize(f_normal);
	float reflectivity = param[1].z;
	fragcolor = apply_lights(fragcolor, fragnormal, tex_color.rgb, reflectivity, 0.0, shadow_tone);

	vec4 color = vec4(apply_fog(fragcolor), alpha_mult);
	if (POSTFX_ENABLED)
	{
		out_color = color;
	}
	else
	{
		out_color = tonemap(color);
	}
	if (MOTIONBLUR_ENABLED)
	{
		vec2 a = (f_clip_future_pos.xy / f_clip_future_pos.w) * 0.5 + 0.5;
		vec2 b = (f_clip_pos.xy / f_clip_pos.w) * 0.5 + 0.5;
		out_motion = vec4(a - b, 0.0f, 0.0f);
	}
}
