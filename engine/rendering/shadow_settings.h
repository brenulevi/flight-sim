#pragma once

struct DirectionalShadowSettings
{
    int resolution = 1024;
    // Zero uses the light's shadow extent for depth as well.
    float depthExtent = 0.0f;
    float snapTexels = 0.0f;
    float offsetFactor = 3.0f;
    float offsetUnits = 4.0f;
};
