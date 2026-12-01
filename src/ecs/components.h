#pragma once

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

class Mesh;

struct Transform
{
    glm::vec3 position{0.0f};
    glm::quat rotation{1.0f, 0.0f, 0.0f, 0.0f};
};

struct MeshInstance
{
    const Mesh& mesh;
};
