#pragma once

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

class PerspectiveCamera
{
public:
    PerspectiveCamera(float verticalFovRadians, float nearPlane, float farPlane);

    void lookAt(const glm::vec3& position, const glm::vec3& target,
                const glm::vec3& up = glm::vec3(0.0f, 1.0f, 0.0f));
    const glm::vec3& position() const;
    const glm::mat4& view() const;
    void setZoom(float magnification);
    glm::mat4 projection(float aspectRatio) const;

private:
    float verticalFovRadians_;
    float nearPlane_;
    float farPlane_;
    float zoom_ = 1.0f;
    glm::vec3 position_{0.0f};
    glm::mat4 view_{1.0f};
};
