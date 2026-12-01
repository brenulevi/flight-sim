#include "render_system.h"

#include <algorithm>
#include <stdexcept>
#include <cmath>

#include <entt/entity/registry.hpp>
#include <glm/ext/matrix_transform.hpp>

#include "ecs/components.h"

glm::mat4 entityModelMatrix(const entt::registry& entities, entt::entity entity)
{
    std::vector<entt::entity> hierarchy;
    while (entity != entt::null)
    {
        if (!entities.valid(entity) || !entities.all_of<Transform>(entity))
            throw std::runtime_error("Renderable hierarchy requires valid entities with Transform");
        if (std::ranges::find(hierarchy, entity) != hierarchy.end())
            throw std::runtime_error("Renderable hierarchy contains a cycle");
        hierarchy.push_back(entity);
        const auto* parent = entities.try_get<Parent>(entity);
        entity = parent ? parent->entity : entt::null;
    }
    glm::mat4 model{1.0f};
    for (auto it = hierarchy.rbegin(); it != hierarchy.rend(); ++it)
    {
        const auto& transform = entities.get<Transform>(*it);
        const float length = glm::length(transform.rotation);
        if (!std::isfinite(length) || length < 0.0001f) throw std::runtime_error("Transform requires a valid rotation");
        model *= glm::translate(glm::mat4{1}, transform.position) * glm::mat4_cast(transform.rotation / length) *
                 glm::scale(glm::mat4{1}, transform.scale);
    }
    return model;
}

void collectRenderItems(const entt::registry& entities, RenderQueue& queue)
{
    const auto view = entities.view<const Transform, const MeshRenderer>();
    for (const auto entity : view)
    {
        const auto& mesh = view.get<const MeshRenderer>(entity);
        if (!mesh.visible) continue;
        if (!mesh.mesh || !mesh.material) throw std::runtime_error("Visible MeshRenderer requires mesh and material");
        queue.push_back({*mesh.mesh, *mesh.material, entityModelMatrix(entities, entity), mesh.castsShadow});
    }
}
