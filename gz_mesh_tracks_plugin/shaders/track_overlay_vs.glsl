// Track Overlay Vertex Shader
// Inspired by asv_wave_sim approach but implemented independently
// for wheel track visualization on terrain

#version 330 core

// Input vertex attributes
in vec4 vertex;
in vec2 uv0;

// Output to fragment shader
out vec2 fragTexCoord;

// Uniforms
uniform mat4 worldViewProj;

void main()
{
    // Transform vertex position
    gl_Position = worldViewProj * vertex;
    
    // Pass texture coordinates to fragment shader
    fragTexCoord = uv0;
}
