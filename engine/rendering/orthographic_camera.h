#pragma once

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

class OrthographicCamera
{
public:
    OrthographicCamera(float left, float right, float bottom, float top, float nearPlane = -1, float farPlane = 1);
    void setBounds(float left, float right, float bottom, float top, float nearPlane = -1, float farPlane = 1);
    void lookAt(const glm::vec3& position, const glm::vec3& target, const glm::vec3& up = {0,1,0});
    const glm::mat4& projection() const { return projection_; }
    const glm::mat4& view() const { return view_; }
    const glm::vec3& position() const { return position_; }
    glm::mat4 viewProjection() const { return projection_ * view_; }

private:
    glm::mat4 projection_{1}, view_{1};
    glm::vec3 position_{0};
};
