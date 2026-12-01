#pragma once

#include <cstddef>
#include <glm/vec2.hpp>
#include "rendering/perspective_camera.h"

class Input;
class Terrain;
struct Aircraft;
struct Transform;

class FlightCamera
{
public:
    FlightCamera(const Terrain& terrain, PerspectiveCamera& camera);
    void toggle(Aircraft& aircraft, const Transform& pose);
    void cycleZoom();
    void setAimZoom(bool held);
    void updateFree(const Input& input, float deltaSeconds, const glm::vec2& mouse);
    void updateLookAround(bool held, float deltaSeconds, const glm::vec2& mouse);
    void updateChase(const Transform& pose, const Aircraft& aircraft, const glm::vec3& crashPoint, float deltaSeconds);
    void resetChase(const glm::vec3& direction);
    const PerspectiveCamera& camera() const { return camera_; }
    const PerspectiveCamera& steeringCamera() const { return steeringCamera_; }
    bool flying() const { return flying_; }
    const glm::vec3& freePosition() const { return position_; }
    glm::vec3 forward() const;

private:
    void applyZoom();
    const Terrain& terrain_;
    PerspectiveCamera& camera_;
    PerspectiveCamera steeringCamera_;
    glm::vec3 position_;
    glm::vec3 chaseDirection_{0, 0, -1};
    bool flying_ = true;
    float yaw_ = -0.50f;
    float pitch_ = -0.36f;
    float lookYaw_ = 0;
    float lookPitch_ = 0;
    std::size_t zoomIndex_ = 0;
    bool aimZoom_ = false;
};
