#include "flight_camera.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <glm/geometric.hpp>
#include <glm/gtc/constants.hpp>
#include "flight_math.h"
#include "flight_model.h"
#include "terrain/terrain.h"

namespace
{
    constexpr glm::vec3 aircraftNose{0, 0, -1};
    constexpr std::array zoomLevels{1.0f, 1.5f, 2.5f};
    constexpr float aimingZoom = 4.0f;
}

FlightCamera::FlightCamera(const Terrain& terrain, PerspectiveCamera& camera)
    : terrain_(terrain), camera_(camera), steeringCamera_(camera),
      position_(0, terrain.heightAt(0, 0) + 115.0f, 0)
{
}

glm::vec3 FlightCamera::forward() const { return directionFromAngles(yaw_, pitch_); }

void FlightCamera::cycleZoom()
{
    zoomIndex_ = (zoomIndex_ + 1) % zoomLevels.size();
    applyZoom();
}

void FlightCamera::setAimZoom(bool held)
{
    aimZoom_ = held;
    applyZoom();
}

void FlightCamera::applyZoom()
{
    const float zoom = aimZoom_ ? aimingZoom : zoomLevels[zoomIndex_];
    camera_.setZoom(zoom);
    steeringCamera_.setZoom(zoom);
}

void FlightCamera::resetChase(const glm::vec3& direction)
{
    chaseDirection_ = direction;
    lookYaw_ = lookPitch_ = 0;
}

void FlightCamera::toggle(Aircraft& aircraft, const Transform& pose)
{
    flying_ = !flying_;
    if (flying_) resetChase(pose.rotation * aircraftNose);
    else
    {
        if (aircraft.pitchAimLocked) aircraft.aim = pose.rotation * aircraftNose;
        aircraft.pitchAimLocked = false;
        aircraft.keyboardSteering = false;
        aircraft.manualPitch = aircraft.manualRoll = aircraft.manualYaw = 0;
        aircraft.wheelBrake = false;
        position_ = camera_.position();
        const auto direction = glm::transpose(glm::mat3(camera_.view())) * aircraftNose;
        yaw_ = std::atan2(direction.x, -direction.z);
        pitch_ = std::asin(std::clamp(direction.y, -1.0f, 1.0f));
        lookYaw_ = lookPitch_ = 0;
    }
}

void FlightCamera::updateFree(const Input& input, float deltaSeconds, const glm::vec2& mouse)
{
    constexpr float turnRate = 1.5f;
    constexpr float sensitivity = 0.0025f;
    yaw_ += keyAxis(input, GLFW_KEY_RIGHT, GLFW_KEY_LEFT) * turnRate * deltaSeconds + mouse.x * sensitivity;
    pitch_ = std::clamp(pitch_ + keyAxis(input, GLFW_KEY_UP, GLFW_KEY_DOWN) * turnRate * deltaSeconds -
                       mouse.y * sensitivity, -1.45f, 1.45f);

    const auto forward = directionFromAngles(yaw_, pitch_);
    const glm::vec3 right{std::cos(yaw_), 0.0f, std::sin(yaw_)};
    const glm::vec3 up{0, 1, 0};
    const glm::vec3 travel = forward * keyAxis(input, GLFW_KEY_W, GLFW_KEY_S) +
                             right * keyAxis(input, GLFW_KEY_D, GLFW_KEY_A) +
                             up * keyAxis(input, GLFW_KEY_SPACE, GLFW_KEY_LEFT_CONTROL);
    const float speed = input.key(GLFW_KEY_LEFT_SHIFT).down ? 260.0f : 85.0f;
    position_ += travel * (speed * deltaSeconds / std::max(1.0f, glm::length(travel)));
    position_.y = std::max(position_.y, terrain_.heightAt(position_.x, position_.z) + 6.0f);
    camera_.lookAt(position_, position_ + forward);
}

void FlightCamera::updateLookAround(bool held, float deltaSeconds, const glm::vec2& mouse)
{
    if (held && flying_)
    {
        constexpr float sensitivity = 0.0025f;
        lookYaw_ = std::remainder(lookYaw_ + mouse.x * sensitivity, glm::two_pi<float>());
        lookPitch_ = std::clamp(lookPitch_ - mouse.y * sensitivity, -1.4f, 1.4f);
    }
    else
    {
        const float response = std::exp(-14.0f * std::max(deltaSeconds, 0.0f));
        lookYaw_ *= response;
        lookPitch_ *= response;
        if (std::abs(lookYaw_) < 0.0001f) lookYaw_ = 0;
        if (std::abs(lookPitch_) < 0.0001f) lookPitch_ = 0;
    }
}

void FlightCamera::updateChase(const Transform& pose, const Aircraft& aircraft, const glm::vec3& crashPoint, float deltaSeconds)
{
    if (aircraft.crashed)
    {
        lookYaw_ = lookPitch_ = 0;
        const float heading = std::atan2(chaseDirection_.x, -chaseDirection_.z);
        const auto toImpact = crashPoint - pose.position;
        const float separation = glm::length(toImpact);
        const float impactWeight = 1.0f - glm::smoothstep(22.0f, 55.0f, separation);
        const auto target = pose.position + toImpact * (0.5f * impactWeight);
        const float pullBack = 0.32f * separation * impactWeight;
        auto eye = target - directionFromAngles(heading, 0.0f) * (31.0f + pullBack) + glm::vec3{0, 16.0f, 0};
        eye.y = std::max(eye.y, terrain_.heightAt(eye.x, eye.z) + 3.0f);
        camera_.lookAt(eye, target);
        return;
    }
    const auto nose = pose.rotation * aircraftNose;
    const float heading = std::atan2(nose.x, -nose.z);
    const float elevation = std::asin(std::clamp(nose.y, -1.0f, 1.0f));
    const auto wantedDirection = directionFromAngles(heading, std::clamp(elevation, -0.7f, 0.7f));
    const auto blended = glm::mix(chaseDirection_, wantedDirection, 1.0f - std::exp(-deltaSeconds * 7.5f));
    chaseDirection_ = glm::dot(blended, blended) > 0.01f ? glm::normalize(blended) : wantedDirection;
    const auto placeCamera = [&](PerspectiveCamera& camera, const glm::vec3& direction) {
        auto eye = pose.position - direction * 26.0f + glm::vec3{0, 7.0f, 0};
        eye.y = std::max(eye.y, terrain_.heightAt(eye.x, eye.z) + 3.0f);
        camera.lookAt(eye, pose.position + direction * 19.0f);
    };
    // Steering stays in the chase frame even while the visible camera returns from a free look.
    placeCamera(steeringCamera_, chaseDirection_);
    const float chaseHeading = std::atan2(chaseDirection_.x, -chaseDirection_.z);
    const float chasePitch = std::asin(std::clamp(chaseDirection_.y, -1.0f, 1.0f));
    placeCamera(camera_, directionFromAngles(chaseHeading + lookYaw_, std::clamp(chasePitch + lookPitch_, -1.4f, 1.4f)));
}
