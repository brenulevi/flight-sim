#include "perspective_camera.h"

#include <cmath>
#include <numbers>
#include <stdexcept>

#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>

PerspectiveCamera::PerspectiveCamera(float verticalFovRadians, float nearPlane, float farPlane)
    : verticalFovRadians_(verticalFovRadians), nearPlane_(nearPlane), farPlane_(farPlane)
{
    if (!(verticalFovRadians > 0.0f && verticalFovRadians < std::numbers::pi_v<float> &&
          nearPlane > 0.0f && farPlane > nearPlane && std::isfinite(farPlane)))
    {
        throw std::invalid_argument("Invalid perspective camera frustum");
    }
}

void PerspectiveCamera::lookAt(const glm::vec3& position, const glm::vec3& target, const glm::vec3& up)
{
    view_ = glm::lookAtRH(position, target, up);
    position_ = position;
}

const glm::vec3& PerspectiveCamera::position() const
{
    return position_;
}

const glm::mat4& PerspectiveCamera::view() const
{
    return view_;
}

glm::mat4 PerspectiveCamera::projection(float aspectRatio) const
{
    if (!(aspectRatio > 0.0f && std::isfinite(aspectRatio)))
    {
        throw std::invalid_argument("Perspective camera aspect ratio must be positive and finite");
    }

    return glm::perspectiveRH_NO(verticalFovRadians_, aspectRatio, nearPlane_, farPlane_);
}
