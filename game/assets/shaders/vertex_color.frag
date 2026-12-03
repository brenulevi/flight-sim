#version 330 core

in vec3 worldPosition;
in vec3 surfaceColor;
in vec4 lightPosition;
in float sunFacing;
flat in float upFacing;

uniform sampler2D directionalShadowMap;
uniform vec3 cameraPosition;
struct DirectionalLight { vec3 direction; vec3 color; };
uniform DirectionalLight directionalLight;
uniform vec3 materialTint;
uniform vec3 ambientLight;
uniform vec3 runwayBounds; // Center X, north Z, south Z
uniform float runwayHalfWidth;
uniform float runwayElevation;
uniform vec3 groundMarkerCenter;
uniform float groundMarkerEnabled;

out vec4 fragmentColor;
vec3 applyAtmosphericFog(vec3 color, vec3 eye, vec3 surface);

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

float stripeCoverage(float center, float footprint, float start, float end)
{
    float low = max(start, center - 0.5 * footprint);
    float high = min(end, center + 0.5 * footprint);
    return max(high - low, 0.0) / footprint;
}

float dashIntegral(float z)
{
    // Integrate the repeating 16 m painted and 16 m unpainted intervals.
    return floor(z / 32.0) * 16.0 + min(mod(z, 32.0), 16.0);
}

vec3 runwayColor()
{
    // Derivatives are taken before testing the runway bounds and surface normal.
    vec2 footprint = max(fwidth(worldPosition.xz), vec2(0.0001));
    float x = worldPosition.x - runwayBounds.x;
    float fromNorth = worldPosition.z - runwayBounds.y;
    float fromSouth = runwayBounds.z - worldPosition.z;
    if (abs(x) >= runwayHalfWidth || fromNorth <= 0.0 || fromSouth <= 0.0 ||
        upFacing < 0.99 || abs(worldPosition.y - runwayElevation) > 0.015)
        return surfaceColor;

    float thresholdWidth = runwayHalfWidth - 4.0;
    float threshold = stripeCoverage(x, footprint.x, -thresholdWidth, thresholdWidth) *
        (stripeCoverage(fromNorth, footprint.y, 12.0, 16.0) + stripeCoverage(fromSouth, footprint.y, 12.0, 16.0));

    float lastDash = runwayBounds.z - runwayBounds.y - 32.0;
    float dashStart = clamp(fromNorth - 0.5 * footprint.y, 32.0, lastDash);
    float dashEnd = clamp(fromNorth + 0.5 * footprint.y, 32.0, lastDash);
    float centerDash = stripeCoverage(x, footprint.x, -0.45, 0.45) *
        (dashIntegral(dashEnd) - dashIntegral(dashStart)) / footprint.y;

    float edge = runwayHalfWidth - 2.0;
    float edgeLines = stripeCoverage(x, footprint.x, edge - 0.45, edge + 0.45) +
        stripeCoverage(x, footprint.x, -edge - 0.45, -edge + 0.45);
    float paint = clamp(threshold + centerDash + edgeLines, 0.0, 1.0);
    return mix(vec3(0.22, 0.23, 0.24), vec3(0.88, 0.87, 0.80), paint);
}

void main()
{
    vec3 color = runwayHalfWidth > 0.0 ? runwayColor() : surfaceColor;
    vec3 litColor = color * materialTint * (ambientLight + directionalLight.color * sunFacing * sunVisibility());
    if (groundMarkerEnabled > 0.5)
    {
        vec2 offset = worldPosition.xz - groundMarkerCenter.xz;
        float radius = length(offset);
        float diamond = abs(offset.x) + abs(offset.y);
        float footprint = clamp(fwidth(radius), 0.08, 0.8);
        float ring = 1.0 - smoothstep(0.35, 0.35 + footprint, abs(radius - 5.0));
        float gaps = smoothstep(0.4, 0.7 + footprint, min(abs(offset.x), abs(offset.y)));
        float center = 1.0 - smoothstep(0.65, 0.65 + footprint, diamond);
        float height = 1.0 - smoothstep(8.0, 16.0, abs(worldPosition.y - groundMarkerCenter.y));
        litColor = mix(litColor, vec3(1.0, 0.72, 0.16), max(center, ring * gaps) * height);
    }
    fragmentColor = vec4(applyAtmosphericFog(litColor, cameraPosition, worldPosition), 1.0);
}
