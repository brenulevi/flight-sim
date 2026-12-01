#pragma once

#include <glm/vec3.hpp>

struct DirectionalLight
{
    glm::vec3 direction;
    glm::vec3 color;
    glm::vec3 shadowCenter;
    float shadowExtent;
};

struct SpotLight
{
    glm::vec3 position;
    glm::vec3 direction;
    glm::vec3 color;
    float innerAngleRadians;
    float outerAngleRadians;
    float range;
};

struct PointLight
{
    glm::vec3 position;
    glm::vec3 color;
    float range;
};

struct SceneLighting
{
    glm::vec3 ambient;
    DirectionalLight directional;
    SpotLight spot;
    PointLight point;
};
