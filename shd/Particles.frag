#version 460 core

out vec4 fragment_color;

flat in vec4 particle_color;
flat in vec3 particle_center;
flat in float particle_radius;
flat in mat4 inverse_view;
flat in mat4 inverse_projection;

const uint n_max = 16;

struct Light
{
	vec4 m_color;
	vec4 m_vector;
};

layout(std140, binding = 1) uniform screen { float width, height; };
layout(std140, binding = 0) uniform camera { mat4 view, projection; };
layout(std140, binding = 3) uniform lights { vec4 ambient; uvec4 counters; Light points[n_max]; Light directions[n_max]; };

void main(void)
{
	//ray through the fragment (view space)
	const vec2 xn = 2 * gl_FragCoord.xy / vec2(width, height) - 1;
	const vec4 p1 = inverse_projection * vec4(xn, -1, 1);
	const vec4 p2 = inverse_projection * vec4(xn, +1, 1);
	const vec3 ro = p1.xyz / p1.w;
	const vec3 rd = normalize(p2.xyz / p2.w - ro);
	//ray-sphere intersection
	const vec3 oc = ro - particle_center;
	const float b = dot(oc, rd);
	const float c = dot(oc, oc) - particle_radius * particle_radius;
	const float h = b * b - c;
	if(h < 0) discard;
	const vec3 xs = ro + (-b - sqrt(h)) * rd;
	//depth
	const vec4 xc = projection * vec4(xs, 1);
	gl_FragDepth = 0.5 * (gl_DepthRange.diff * xc.z / xc.w + gl_DepthRange.near + gl_DepthRange.far);
	//world space
	const vec3 xw = (inverse_view * vec4(xs, 1)).xyz;
	const vec3 nw = normalize(mat3(inverse_view) * (xs - particle_center));
	//lights
	const uint n_points = counters[0];
	const uint n_directions = counters[1];
	fragment_color.a = particle_color.a;
	fragment_color.rgb = particle_color.rgb * ambient.rgb;
	for(uint i = 0; i < n_directions; i++)
	{
		const float dd = dot(nw, normalize(directions[i].m_vector.xyz));
		if(dd > 0) fragment_color.rgb += dd * particle_color.rgb * directions[i].m_color.rgb;
	}
	for(uint i = 0; i < n_points; i++)
	{
		const float rp = length(points[i].m_vector.xyz - xw);
		const float dp = dot(nw, normalize(points[i].m_vector.xyz - xw));
		if(dp > 0) fragment_color.rgb += dp * particle_color.rgb * points[i].m_color.rgb / rp / rp;
	}
}
