#pragma once

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

struct RenderView
{
    int width;
    int height;
    glm::mat4 projection;
    glm::mat4 view;
    glm::vec3 cameraPosition;

    glm::mat4 viewProjection() const { return projection * view; }
};
