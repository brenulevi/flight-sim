#version 330 core

in vec3 worldPosition;
in vec3 surfaceColor;
in vec4 lightPosition;
in float sunFacing;
flat in float upFacing;

uniform sampler2D directionalShadowMap;
uniform vec3 cameraPosition;
uniform vec3 fogColor;
uniform bool fogEnabled;
struct DirectionalLight { vec3 direction; vec3 color; };
uniform DirectionalLight directionalLight;
uniform vec3 materialTint;
uniform vec3 ambientLight;
uniform float fogStart;
uniform float fogEnd;
uniform vec3 runwayBounds; // Center X, north Z, south Z
uniform float runwayHalfWidth;
uniform float runwayElevation;

out vec4 fragmentColor;

float sunVisibility()
{
    vec3 projected = lightPosition.xyz / lightPosition.w;
    float edge = max(abs(projected.x), abs(projected.y));
    if (sunFacing <= 0.0 || edge >= 1.0 || abs(projected.z) >= 1.0)
        return 1.0;

    vec3 shadowCoord = projected * 0.5 + 0.5;
    float bias = mix(0.00035, 0.00012, sunFacing);
    vec2 texel = 1.0 / vec2(textureSize(directionalShadowMap, 0));
    float visible = 0.0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x)
        {
            float depth = texture(directionalShadowMap, shadowCoord.xy + vec2(x, y) * texel).r;
            visible += shadowCoord.z - bias <= depth ? 1.0 : 0.0;
        }
    return mix(visible / 9.0, 1.0, smoothstep(0.80, 1.0, edge));
}

vec3 runwayColor()
{
    float across = abs(worldPosition.x - runwayBounds.x);
    float fromNorth = worldPosition.z - runwayBounds.y;
    float fromSouth = runwayBounds.z - worldPosition.z;
    if (across >= runwayHalfWidth || fromNorth <= 0.0 || fromSouth <= 0.0 ||
        upFacing < 0.99 || abs(worldPosition.y - runwayElevation) > 0.015)
        return surfaceColor;

    float fromEnd = min(fromNorth, fromSouth);
    bool threshold = fromEnd >= 12.0 && fromEnd < 16.0 && across < runwayHalfWidth - 4.0;
    bool centerDash = fromEnd >= 32.0 && mod(fromNorth, 32.0) < 16.0 && across < 0.45;
    bool edgeLine = abs(across - (runwayHalfWidth - 2.0)) < 0.45;
    return threshold || centerDash || edgeLine ? vec3(0.88, 0.87, 0.80) : vec3(0.22, 0.23, 0.24);
}

void main()
{
    float distanceToCamera = length(worldPosition.xz - cameraPosition.xz);
    float fog = fogEnabled ? smoothstep(fogStart, fogEnd, distanceToCamera) : 0.0;
    vec3 color = runwayHalfWidth > 0.0 ? runwayColor() : surfaceColor;
    vec3 litColor = color * materialTint * (ambientLight + directionalLight.color * sunFacing * sunVisibility());
    fragmentColor = vec4(mix(litColor, fogColor, fog), 1.0);
}
