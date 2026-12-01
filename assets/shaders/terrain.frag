#version 330 core

in vec3 worldPosition;
in vec3 surfaceColor;
in vec4 lightPosition;
in float sunFacing;

uniform sampler2D sunShadowMap;
uniform vec3 cameraPosition;
uniform vec3 skyColor;
uniform float fogStart;
uniform float fogEnd;
uniform bool showWireframe;
uniform float chunkSize;

out vec4 fragmentColor;

float sunVisibility()
{
    vec3 projected = lightPosition.xyz / lightPosition.w;
    float edge = max(abs(projected.x), abs(projected.y));
    if (sunFacing <= 0.0 || edge >= 1.0 || abs(projected.z) >= 1.0)
        return 1.0;

    vec3 shadowCoord = projected * 0.5 + 0.5;
    float bias = mix(0.00035, 0.00012, sunFacing);
    vec2 texel = 1.0 / vec2(textureSize(sunShadowMap, 0));
    float visible = 0.0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x)
        {
            float depth = texture(sunShadowMap, shadowCoord.xy + vec2(x, y) * texel).r;
            visible += shadowCoord.z - bias <= depth ? 1.0 : 0.0;
        }
    return mix(visible / 9.0, 1.0, smoothstep(0.80, 1.0, edge));
}

void main()
{
    float distanceToCamera = length(worldPosition.xz - cameraPosition.xz);
    float fog = smoothstep(fogStart, fogEnd, distanceToCamera);
    if (showWireframe)
    {
        vec2 chunkEdge = abs(worldPosition.xz - round(worldPosition.xz / chunkSize) * chunkSize);
        bool atChunkEdge = min(chunkEdge.x, chunkEdge.y) < 0.02;
        vec3 lineColor = atChunkEdge ? vec3(0.97, 0.71, 0.25) : vec3(0.11, 0.19, 0.12);
        fragmentColor = vec4(mix(lineColor, skyColor, fog), 1.0);
        return;
    }
    vec3 litColor = surfaceColor * (0.48 + 0.52 * sunFacing * sunVisibility());
    fragmentColor = vec4(mix(litColor, skyColor, fog), 1.0);
}
