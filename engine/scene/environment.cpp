#include "environment.h"

#include <cmath>
#include <stdexcept>

void SceneEnvironment::validate() const
{
    if (!std::isfinite(sky.intensity) || sky.intensity < 0.0f || !std::isfinite(sky.rotationRadians))
    {
        throw std::invalid_argument("Sky intensity must be nonnegative and sky rotation must be finite");
    }
    if (fog.enabled && (!std::isfinite(fog.start) || !std::isfinite(fog.end) ||
                        fog.start < 0.0f || fog.end <= fog.start))
    {
        throw std::invalid_argument("Fog requires finite distances with 0 <= start < end");
    }
}
