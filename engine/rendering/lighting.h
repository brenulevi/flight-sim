#pragma once

#include <glm/vec3.hpp>
#include <glm/trigonometric.hpp>

#include <entt/entity/fwd.hpp>

#include "shadow_settings.h"

struct DirectionalLight
{
    glm::vec3 direction{0.0f, -1.0f, 0.0f};
    glm::vec3 color{0.0f};
    glm::vec3 shadowCenter{0.0f};
    float shadowExtent = 5.0f;
    DirectionalShadowSettings shadows;
};

struct SpotLight
{
    glm::vec3 position{0.0f};
    glm::vec3 direction{0.0f, -1.0f, 0.0f};
    glm::vec3 color{0.0f};
    float innerAngleRadians = glm::radians(13.0f);
    float outerAngleRadians = glm::radians(25.0f);
    float range = 10.0f;
};

struct PointLight
{
    glm::vec3 position{0.0f};
    glm::vec3 color{0.0f};
    float range = 10.0f;
};

struct SceneLighting
{
    DirectionalLight directional;
    SpotLight spot;
    PointLight point;
};

// Extracts transformed entity light data for the renderer.
// Nonambient lights require Transform. Throws for missing transforms, invalid
// shadow/range/cone settings, or more than one light of each nonambient type.
SceneLighting collectSceneLighting(const entt::registry& entities);
