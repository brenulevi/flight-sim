#pragma once

#include <cmath>
#include <glm/vec3.hpp>
#include "platform/input.h"

inline glm::vec3 directionFromAngles(float yaw, float pitch)
{
    return {std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
}

inline float keyAxis(const Input& input, int positive, int negative)
{
    return static_cast<float>(input.key(positive).down) - static_cast<float>(input.key(negative).down);
}
