#version 330 core

in VS_OUT
{
  vec3 worldPos;
  vec3 worldNormal;
  vec2 uv;
} fs_in;

out vec4 fragColor;

uniform sampler2D uAlbedoMap;
uniform sampler2D uNormalMap;
uniform sampler2D uRoughnessMap;
uniform sampler2D uTrackMaskMap;
uniform sampler2D uTrackAccumMap;
uniform sampler2D uTrackNormalMap;

uniform vec2 uTerrainSize;
uniform vec3 uTerrainOrigin;
uniform vec2 uAlbedoTiling;
uniform vec2 uTrackMaskTiling;

uniform float uExposure;
uniform float uRoughness;
uniform float uRegolithFactor;
uniform float uShadowBoost;
uniform float uTrackIntensityBase;
uniform float uHasTrackNormalMap;

const vec3 kSunDirection = normalize(vec3(-0.45, 0.35, 0.88));
const vec3 kSkyColor = vec3(0.82, 0.82, 0.85);
const vec3 kSoilTint = vec3(1.02, 0.94, 0.88);

vec2 TerrainUv(vec3 worldPos)
{
  vec2 local = worldPos.xy - uTerrainOrigin.xy;
  return local / max(uTerrainSize, vec2(0.001));
}

float saturate(float v)
{
  return clamp(v, 0.0, 1.0);
}

void SampleTrackMask(vec2 terrainUV,
    out float trackInfluence,
    out float trackNormalMix)
{
  float accum = texture(uTrackAccumMap, terrainUV).r;
  float pattern = texture(uTrackMaskMap, terrainUV * uTrackMaskTiling).r;
  trackInfluence = accum * pattern * uTrackIntensityBase;
  trackNormalMix = saturate(pattern) * accum;
}

vec3 ApplyToneMapping(vec3 color)
{
  // Simple ACES approximation.
  const float a = 2.51;
  const float b = 0.03;
  const float c = 2.43;
  const float d = 0.59;
  const float e = 0.14;
  return clamp((color * (a * color + b)) / (color * (c * color + d) + e),
      0.0, 1.0);
}

void main()
{
  vec2 terrainUV = TerrainUv(fs_in.worldPos);
  vec2 tiledUv = terrainUV * uAlbedoTiling;

  vec3 baseColor = texture(uAlbedoMap, tiledUv).rgb * kSoilTint;
  vec3 worldNormal = normalize(fs_in.worldNormal);
  float roughnessTex = texture(uRoughnessMap, tiledUv).r;

  float trackNormalMix;
  float trackInfluence;
  SampleTrackMask(terrainUV, trackInfluence, trackNormalMix);
  trackInfluence = saturate(trackInfluence);

  float roughness = mix(roughnessTex, uRoughness, 0.5);
  roughness = mix(roughness, uRoughness, trackInfluence);

  if (uHasTrackNormalMap > 0.5 && trackNormalMix > 0.0)
  {
    vec3 trackNormalSample = texture(uTrackNormalMap,
        terrainUV * uTrackMaskTiling).xyz * 2.0 - 1.0;
    vec3 trackNormal = normalize(vec3(trackNormalSample.xy, worldNormal.z));
    worldNormal = normalize(mix(worldNormal, trackNormal, trackNormalMix));
  }

  vec3 lightDir = kSunDirection;
  float NdotL = saturate(dot(worldNormal, lightDir));
  vec3 diffuse = baseColor * (0.2 * kSkyColor + NdotL);

  float shadowFactor = mix(1.0, 1.0 - uShadowBoost, trackInfluence);
  vec3 regolith =
      mix(diffuse, diffuse * (1.0 - uRegolithFactor), trackInfluence);
  vec3 shading = regolith * shadowFactor;
  shading *= uExposure;

  vec3 reflected = mix(shading, kSkyColor * uExposure,
      pow(1.0 - NdotL, 3.0) * (1.0 - roughness));

  vec3 finalColor = ApplyToneMapping(max(vec3(0.0), reflected));
  fragColor = vec4(pow(finalColor, vec3(1.0 / 2.2)), 1.0);
}

