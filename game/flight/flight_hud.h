#pragma once

#include <optional>
#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>

class UiCanvas;
struct Aircraft;

// Flight-specific layout and telemetry. Shapes, text, and rendering belong to UI.
class FlightHud
{
public:
    void build(UiCanvas& canvas, const glm::mat4& viewProjection, int width, int height, const Aircraft& aircraft,
               const glm::quat& orientation, float altitudeAgl, bool targetLocked = false,
               std::optional<float> reloadProgress = std::nullopt,
               std::optional<glm::vec2> airfieldOffset = std::nullopt) const;
};
