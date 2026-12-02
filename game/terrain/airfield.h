#pragma once

namespace Airfield
{
    inline constexpr float centerX = -480.0f;
    inline constexpr float northEnd = -1040.0f;
    inline constexpr float southEnd = -240.0f;
    inline constexpr float halfWidth = 24.0f;
    inline constexpr float elevation = 48.0f;
    inline constexpr float startZ = southEnd - 32.0f;

    inline constexpr bool runway(float x, float z)
    {
        return x >= centerX - halfWidth && x < centerX + halfWidth && z >= northEnd && z < southEnd;
    }

    inline constexpr bool paved(float x, float z)
    {
        return runway(x, z) || (x >= centerX + halfWidth && x < centerX + 72.0f &&
                                z >= southEnd - 104.0f && z < southEnd - 16.0f);
    }
}
