#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>

#include <entt/entity/registry.hpp>
#include <glm/geometric.hpp>
#include "ecs/components.h"
#include "rendering/render_system.h"
#include "rendering/lighting.h"

namespace
{
    void require(bool condition, const char* message)
    {
        if (!condition) throw std::runtime_error(message);
    }
    template<typename Function> void rejected(Function&& function, const char* message)
    {
        try { function(); }
        catch (const std::runtime_error&) { return; }
        throw std::runtime_error(message);
    }
    void hierarchy()
    {
        entt::registry entities;
        const auto parent = entities.create();
        entities.emplace<Transform>(parent, Transform{{10, 0, 0},
            glm::angleAxis(glm::radians(90.0f), glm::vec3{0, 1, 0}), glm::vec3{2}});
        const auto child = entities.create();
        entities.emplace<Transform>(child, Transform{{0, 0, -2}, glm::quat{1, 0, 0, 0}, {0.5f, 1, 1}});
        entities.emplace<Parent>(child, parent);
        const auto model = entityModelMatrix(entities, child);
        require(glm::length(glm::vec3(model * glm::vec4{0, 0, 0, 1}) - glm::vec3{6, 0, 0}) < 0.0001f,
                "Child did not inherit parent position, rotation, and scale");
        require(glm::length(glm::vec3(model * glm::vec4{1, 0, 0, 1}) - glm::vec3{6, 0, -1}) < 0.0001f,
                "Local mesh scale was lost in the hierarchy");
        entities.emplace<PointLightComponent>(child);
        require(glm::length(collectSceneLighting(entities).point.position - glm::vec3{6, 0, 0}) < 0.0001f,
                "Parented light did not follow the same transform hierarchy");
        entities.remove<Parent>(child);
        require(glm::length(glm::vec3(entityModelMatrix(entities, child)[3]) - glm::vec3{0, 0, -2}) < 0.0001f,
                "Detached entity still inherited its old parent");
        entities.emplace<Parent>(child, parent);
        entities.emplace<Parent>(parent, child);
        rejected([&] { entityModelMatrix(entities, child); }, "Cyclic transform hierarchy was accepted");
        entities.remove<Parent>(parent);
        entities.destroy(parent);
        rejected([&] { entityModelMatrix(entities, child); }, "Destroyed parent was accepted");
    }
    void visibility()
    {
        entt::registry entities;
        const auto entity = entities.create();
        entities.emplace<Transform>(entity);
        auto& mesh = entities.emplace<MeshRenderer>(entity);
        mesh.visible = false;
        RenderQueue queue;
        collectRenderItems(entities, queue);
        require(queue.empty(), "Invisible entity entered the render queue");
        mesh.visible = true;
        rejected([&] { collectRenderItems(entities, queue); }, "Missing mesh/material resources were accepted");
    }
}

int main()
{
    try
    {
        hierarchy();
        visibility();
        std::cout << "Mesh hierarchy, scale, parented lights, visibility, and invalid resources passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
