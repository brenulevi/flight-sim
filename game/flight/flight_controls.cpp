#include "flight_controls.h"
#include <algorithm>
#include <cmath>
#include <glm/ext/matrix_transform.hpp>
#include <glm/geometric.hpp>
#include "flight_math.h"
#include "flight_model.h"
#include "rendering/perspective_camera.h"

namespace
{
    glm::vec3 moveAim(const PerspectiveCamera& camera, const glm::vec3& aim, glm::vec2 pixels, int width, int height)
    {
        if (width <= 0 || height <= 0 || pixels == glm::vec2{0.0f})
        {
            return aim;
        }
        const auto projection = camera.projection(static_cast<float>(width) / height);
        const glm::mat3 viewRotation(camera.view());
        auto ray = viewRotation * aim;
        const glm::vec2 offset{2.0f * pixels.x / (width * projection[0][0]),
                               2.0f * pixels.y / (height * projection[1][1])};
        if (ray.z < -0.25f)
        {
            ray += glm::vec3{offset, 0.0f} * -ray.z;
        }
        else
        {
            // Continue steering a target that is already to the side or behind the camera.
            const auto yaw = glm::angleAxis(-std::atan(offset.x), glm::vec3{0, 1, 0});
            const auto pitch = glm::angleAxis(std::atan(offset.y), glm::vec3{1, 0, 0});
            ray = yaw * pitch * ray;
        }
        const auto direction = glm::transpose(viewRotation) * ray;
        const float yaw = std::atan2(direction.x, -direction.z);
        const float pitch = std::clamp(std::atan2(direction.y, std::hypot(direction.x, direction.z)), -1.32f, 1.32f);
        return directionFromAngles(yaw, pitch);
    }

}

void FlightControls::release(Aircraft& airplane, const glm::quat& orientation)
{
    if (airplane.pitchAimLocked) airplane.aim = orientation * glm::vec3{0, 0, -1};
    airplane.pitchAimLocked = false;
    airplane.keyboardSteering = false;
    airplane.manualPitch = airplane.manualRoll = airplane.manualYaw = 0.0f;
    airplane.wheelBrake = false;
}

void FlightControls::update(Aircraft& airplane, const glm::quat& orientation,
                            const PerspectiveCamera& camera, const Input& input,
                            float deltaSeconds, const glm::vec2& mouse, int width, int height) const
{
    if (airplane.crashed)
    {
        return;
    }
    airplane.manualRoll = keyAxis(input, GLFW_KEY_D, GLFW_KEY_A);
    airplane.manualPitch = keyAxis(input, GLFW_KEY_S, GLFW_KEY_W);
    airplane.manualYaw = keyAxis(input, GLFW_KEY_E, GLFW_KEY_Q);
    airplane.wheelBrake = input.key(GLFW_KEY_SPACE).down;
    const bool wasPitchLocked = airplane.pitchAimLocked;
    airplane.pitchAimLocked = input.key(GLFW_KEY_W).down || input.key(GLFW_KEY_S).down;
    airplane.keyboardSteering = airplane.pitchAimLocked || airplane.manualYaw != 0.0f;
    if (airplane.grounded || airplane.pitchAimLocked || wasPitchLocked)
        airplane.aim = orientation * glm::vec3{0, 0, -1};

    if (!airplane.grounded && !airplane.pitchAimLocked && !input.key(GLFW_KEY_C).down && !input.key(GLFW_KEY_C).released)
    {
        // Mouse motion belongs to the camera during free look, including the release frame.
        const glm::vec2 arrows{keyAxis(input, GLFW_KEY_RIGHT, GLFW_KEY_LEFT), keyAxis(input, GLFW_KEY_UP, GLFW_KEY_DOWN)};
        const auto pixels = glm::vec2{mouse.x, -mouse.y} + arrows * (0.7f * height * deltaSeconds);
        airplane.aim = moveAim(camera, airplane.aim, pixels, width, height);
    }
    const bool increaseThrottle = input.key(GLFW_KEY_LEFT_SHIFT).down || input.key(GLFW_KEY_RIGHT_SHIFT).down;
    const bool decreaseThrottle = input.key(GLFW_KEY_LEFT_CONTROL).down || input.key(GLFW_KEY_RIGHT_CONTROL).down;
    const float throttleInput = static_cast<float>(increaseThrottle) - static_cast<float>(decreaseThrottle);
    airplane.throttle = std::clamp(airplane.throttle + throttleInput * 0.65f * deltaSeconds, 0.0f, 1.0f);
    if (input.key(GLFW_KEY_X).pressed)
    {
        airplane.throttle = 0.0f;
    }
}
