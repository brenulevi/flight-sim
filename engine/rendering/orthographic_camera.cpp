#include "orthographic_camera.h"

#include <cmath>
#include <stdexcept>
#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>

OrthographicCamera::OrthographicCamera(float left, float right, float bottom, float top, float nearPlane, float farPlane)
{
    setBounds(left,right,bottom,top,nearPlane,farPlane);
}

void OrthographicCamera::setBounds(float left, float right, float bottom, float top, float nearPlane, float farPlane)
{
    if (!std::isfinite(left) || !std::isfinite(right) || !std::isfinite(bottom) || !std::isfinite(top) ||
        !std::isfinite(nearPlane) || !std::isfinite(farPlane) || right <= left || top == bottom || farPlane <= nearPlane)
        throw std::invalid_argument("Invalid orthographic camera bounds");
    projection_ = glm::orthoRH_NO(left,right,bottom,top,nearPlane,farPlane);
}

void OrthographicCamera::lookAt(const glm::vec3& position, const glm::vec3& target, const glm::vec3& up)
{
    view_ = glm::lookAtRH(position,target,up);
    position_ = position;
}
