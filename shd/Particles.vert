#version 460 core

layout(location = 2) in vec4 color;
layout(location = 1) in float radius;
layout(location = 0) in vec3 position;

flat out vec4 particle_color;
flat out vec3 particle_center;
flat out float particle_radius;
flat out mat4 inverse_view;
flat out mat4 inverse_projection;

layout(std140, binding = 1) uniform screen { float width, height; };
layout(std140, binding = 0) uniform camera { mat4 view, projection; };

void main(void)
{
	//hidden
	if(radius <= 0)
	{
		gl_PointSize = 1;
		gl_Position = vec4(2, 2, 2, 1);
		return;
	}
	//data
	const vec4 xv = view * vec4(position, 1);
	//particle
	particle_color = color;
	particle_radius = radius;
	particle_center = xv.xyz;
	inverse_view = inverse(view);
	inverse_projection = inverse(projection);
	//position
	gl_Position = projection * xv;
	//size: projected diameter in pixels (with margin for perspective)
	gl_PointSize = max(2.0, 1.2 * radius * abs(projection[1][1]) * height / gl_Position.w);
}
