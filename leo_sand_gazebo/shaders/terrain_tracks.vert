#version 330 core

layout(location = 0) in vec3 vertex;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec2 uv0;

uniform mat4 worldviewproj_matrix;
uniform mat4 world_matrix;

out VS_OUT
{
  vec3 worldPos;
  vec3 worldNormal;
  vec2 uv;
} vs_out;

void main()
{
  vec4 worldPosition = world_matrix * vec4(vertex, 1.0);
  vs_out.worldPos = worldPosition.xyz;
  vs_out.worldNormal = normalize(mat3(world_matrix) * normal);
  vs_out.uv = uv0;
  gl_Position = worldviewproj_matrix * vec4(vertex, 1.0);
}

