#pragma once

#include <glm/vec2.hpp>
#include <glm/fwd.hpp>

class Input;
class PerspectiveCamera;
struct Aircraft;

class FlightControls
{
public:
    static void release(Aircraft& aircraft, const glm::quat& orientation);
    void update(Aircraft& aircraft, const glm::quat& orientation, const PerspectiveCamera& camera, const Input& input,
                float deltaSeconds, const glm::vec2& mouse, int width, int height) const;
};
