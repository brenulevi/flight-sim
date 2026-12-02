#pragma once

#include <array>
#include <glm/vec3.hpp>

class Terrain;
struct Aircraft;
struct BodyState;

namespace LandingGear
{
    inline constexpr std::array hubs{glm::vec3{0.0f, -1.20f, -2.55f},
                                     glm::vec3{-1.25f, -1.20f, 0.20f},
                                     glm::vec3{1.25f, -1.20f, 0.20f}};
    inline constexpr float tireRadius = 0.29f;
    inline constexpr float mountDrop = 0.95f;
    inline constexpr float maxCompression = 0.31f;
    inline constexpr float probeStartAboveHub = 0.35f;
    inline constexpr float parkedHeight = -hubs[0].y + tireRadius - 0.07f;
    inline constexpr unsigned int allWheels = (1u << hubs.size()) - 1;
    inline constexpr unsigned int stockStandardWheels = allWheels & ~1u;

    struct Forces
    {
        glm::vec3 force{0};
        glm::vec3 torque{0};
        std::array<float, hubs.size()> compression{};
    };

    float steeringAngle(float rudder, float speed);
    Forces calculate(const Terrain& terrain, const BodyState& body, Aircraft& aircraft);
}
