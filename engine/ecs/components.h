#pragma once

#include <memory>

#include <entt/entity/entity.hpp>

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>
#include <glm/trigonometric.hpp>

#include "rendering/shadow_settings.h"

class Mesh;
class Material;
class ParticleSystem;

struct ParticleEmitter
{
    std::shared_ptr<ParticleSystem> system;
    bool visible = true;
};

struct Transform
{
    glm::vec3 position{0.0f};
    glm::quat rotation{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 scale{1.0f};
};

// Transform is local to Parent when present, otherwise it is in world space.
struct Parent
{
    entt::entity entity = entt::null;
};

struct MeshRenderer
{
    std::shared_ptr<const Mesh> mesh;
    std::shared_ptr<Material> material;
    bool visible = true;
    bool castsShadow = true;
};

// Directional and spot lights shine along Transform's local -Z axis.
// A directional light's position is the center of its shadow volume.
struct DirectionalLightComponent
{
    glm::vec3 color{1.0f};
    float shadowExtent = 5.0f;
    DirectionalShadowSettings shadows;
};

struct PointLightComponent
{
    glm::vec3 color{1.0f};
    float range = 10.0f;
};

struct SpotLightComponent
{
    glm::vec3 color{1.0f};
    float innerAngleRadians = glm::radians(13.0f);
    float outerAngleRadians = glm::radians(25.0f);
    float range = 10.0f;
};
