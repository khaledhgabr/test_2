// Track Overlay Fragment Shader
// Inspired by asv_wave_sim approach but implemented independently
// for wheel track visualization on terrain

#version 330 core

// Input from vertex shader
in vec2 fragTexCoord;

// Output color
out vec4 fragColor;

// Uniforms
uniform sampler2D baseTexture;    // Sand/terrain albedo texture
uniform sampler2D trackMask;      // Dynamic track mask texture (grayscale)
uniform float trackStrength;      // How dark the tracks appear (0.0 - 1.0)

void main()
{
    // Sample the base terrain texture
    vec4 baseColor = texture(baseTexture, fragTexCoord);
    
    // Sample the track mask (grayscale: 1.0 = no track, 0.0 = full track)
    float mask = texture(trackMask, fragTexCoord).r;
    
    // Apply track darkening effect
    // mask = 1.0 means no track (full brightness)
    // mask = 0.0 means full track (darkened by trackStrength)
    float darkening = mix(1.0 - trackStrength, 1.0, mask);
    
    // Output final color with track effect
    fragColor = vec4(baseColor.rgb * darkening, baseColor.a);
}
