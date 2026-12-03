#pragma once

#include <array>
#include <cstddef>
#include <glm/gtc/quaternion.hpp>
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
    inline constexpr float tireHalfWidth = 0.11f;
    inline constexpr float mountDrop = 0.95f;
    inline constexpr float maxCompression = 0.31f;
    inline constexpr float probeStartAboveHub = 0.35f;
    inline constexpr float parkedHeight = -hubs[0].y + tireRadius - 0.07f;
    inline constexpr std::size_t maxWheels = 8;
    inline constexpr unsigned int stockWheels = (1u << hubs.size()) - 1;
    inline constexpr unsigned int stockStandardWheels = stockWheels & ~1u;

    constexpr std::array<glm::vec3, maxWheels> stockHubs()
    {
        std::array<glm::vec3, maxWheels> result{};
        for (std::size_t i = 0; i < hubs.size(); ++i) result[i] = hubs[i];
        return result;
    }

    struct Forces
    {
        glm::vec3 force{0};
        glm::vec3 torque{0};
        std::array<float, maxWheels> compression{};
    };

    float steeringAngle(float rudder, float speed);
    glm::quat wheelRotation(const Aircraft& aircraft, std::size_t wheel, float steering);
    float tireGroundReach(const Aircraft& aircraft, std::size_t wheel, glm::quat bodyRotation, float steering = 0);
    Forces calculate(const Terrain& terrain, const BodyState& body, Aircraft& aircraft);
}
