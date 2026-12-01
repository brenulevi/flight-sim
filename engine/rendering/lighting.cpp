#include "lighting.h"

#include <cmath>
#include <stdexcept>
#include <string>

#include <entt/entity/registry.hpp>
#include <glm/geometric.hpp>

#include "ecs/components.h"
#include "render_system.h"

namespace
{
    template<typename Component>
    entt::entity singleLight(const entt::registry& entities, const char* name)
    {
        entt::entity result = entt::null;
        for (const auto entity : entities.view<const Component>())
        {
            if (result != entt::null)
            {
                throw std::runtime_error(std::string("Renderer supports only one ") + name + " light");
            }
            if (!entities.all_of<Transform>(entity))
            {
                throw std::runtime_error(std::string(name) + " light requires Transform");
            }
            result = entity;
        }
        return result;
    }

    glm::vec3 lightDirection(const glm::mat4& model)
    {
        const glm::vec3 direction(model * glm::vec4{0, 0, -1, 0});
        const float length = glm::length(direction);
        if (!std::isfinite(length) || length < 0.0001f)
        {
            throw std::runtime_error("Light requires a valid rotation");
        }
        return direction / length;
    }

    void requireRange(float value, const char* name)
    {
        // The renderer uses a 0.1-unit near plane for all shadow maps.
        if (!std::isfinite(value) || value <= 0.1f)
        {
            throw std::runtime_error(std::string(name) + " must exceed the 0.1-unit shadow near plane");
        }
    }
}

SceneLighting collectSceneLighting(const entt::registry& entities)
{
    SceneLighting lights;
    if (const auto entity = singleLight<DirectionalLightComponent>(entities, "directional"); entity != entt::null)
    {
        const auto model = entityModelMatrix(entities, entity);
        const auto& light = entities.get<DirectionalLightComponent>(entity);
        requireRange(light.shadowExtent, "Directional shadow extent");
        if (light.shadows.resolution <= 0 || !std::isfinite(light.shadows.depthExtent) ||
            light.shadows.depthExtent < 0.0f || !std::isfinite(light.shadows.snapTexels) ||
            light.shadows.snapTexels < 0.0f || !std::isfinite(light.shadows.offsetFactor) ||
            !std::isfinite(light.shadows.offsetUnits))
            throw std::runtime_error("Directional shadow settings are invalid");
        lights.directional = {lightDirection(model), light.color, glm::vec3(model[3]), light.shadowExtent, light.shadows};
    }
    if (const auto entity = singleLight<SpotLightComponent>(entities, "spot"); entity != entt::null)
    {
        const auto model = entityModelMatrix(entities, entity);
        const auto& light = entities.get<SpotLightComponent>(entity);
        requireRange(light.range, "Spot light range");
        if (!std::isfinite(light.innerAngleRadians) || !std::isfinite(light.outerAngleRadians) ||
            light.innerAngleRadians < 0.0f || light.innerAngleRadians >= light.outerAngleRadians ||
            light.outerAngleRadians >= glm::radians(90.0f))
        {
            throw std::runtime_error("Spot light requires 0 <= inner angle < outer angle < 90 degrees");
        }
        lights.spot = {glm::vec3(model[3]), lightDirection(model), light.color,
                       light.innerAngleRadians, light.outerAngleRadians, light.range};
    }
    if (const auto entity = singleLight<PointLightComponent>(entities, "point"); entity != entt::null)
    {
        const auto model = entityModelMatrix(entities, entity);
        const auto& light = entities.get<PointLightComponent>(entity);
        requireRange(light.range, "Point light range");
        lights.point = {glm::vec3(model[3]), light.color, light.range};
    }
    return lights;
}
