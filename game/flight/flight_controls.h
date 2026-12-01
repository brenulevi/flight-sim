#pragma once

#include <glm/vec2.hpp>

class Input;
class PerspectiveCamera;
struct Aircraft;

class FlightControls
{
public:
    void update(Aircraft& aircraft, const PerspectiveCamera& camera, const Input& input,
                float deltaSeconds, const glm::vec2& mouse, int width, int height) const;
};
