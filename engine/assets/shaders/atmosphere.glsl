uniform bool skyGradientEnabled;
uniform vec3 skyHorizonColor;
uniform vec3 skyZenithColor;
uniform vec3 skySunGlow;
uniform vec3 skySunDirection;
uniform float skyIntensity;

uniform bool fogEnabled;
uniform vec3 fogColor;
uniform float fogStart;
uniform float fogEnd;
uniform float fogBaseHeight;
uniform float fogScaleHeight;
uniform float fogHeightDensity;

vec3 atmosphericColor(vec3 direction)
{
    float elevation = smoothstep(0.0, 0.85, direction.y);
    float sunAlignment = max(dot(direction, skySunDirection), 0.0);
    return (mix(skyHorizonColor, skyZenithColor, elevation) + skySunGlow * pow(sunAlignment, 8.0)) * skyIntensity;
}

vec3 gradientSkyColor(vec3 direction)
{
    float disk = smoothstep(0.99990, 0.99996, dot(direction, skySunDirection));
    disk *= smoothstep(0.0, 0.01, direction.y);
    return mix(atmosphericColor(direction), vec3(1.0, 0.96, 0.82) * skyIntensity, disk);
}

float averageFogDensity(float cameraHeight, float surfaceHeight)
{
    float low = min(cameraHeight, surfaceHeight) - fogBaseHeight;
    float high = max(cameraHeight, surfaceHeight) - fogBaseHeight;
    float span = high - low;
    // Integrate exponential density along the ray, with constant density below the base height.
    if (span < 0.01 * fogScaleHeight)
        return exp(-max(0.5 * (low + high), 0.0) / fogScaleHeight);
    float belowBase = max(-low, 0.0) - max(-high, 0.0);
    float aboveBase = fogScaleHeight * (exp(-max(low, 0.0) / fogScaleHeight) - exp(-max(high, 0.0) / fogScaleHeight));
    return clamp((belowBase + aboveBase) / span, 0.0, 1.0);
}

vec3 applyAtmosphericFog(vec3 color, vec3 eye, vec3 surface)
{
    if (!fogEnabled) return color;
    vec3 ray = surface - eye;
    float visibility = 1.0 - smoothstep(fogStart, fogEnd, length(ray.xz));
    float distanceToSurface = length(ray);
    if (fogHeightDensity > 0.0)
        visibility *= exp(-fogHeightDensity * averageFogDensity(eye.y, surface.y) * distanceToSurface);
    vec3 hazeColor = skyGradientEnabled ? atmosphericColor(ray / max(distanceToSurface, 0.001)) : fogColor;
    return mix(hazeColor, color, visibility);
}
