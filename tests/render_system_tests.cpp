#include <cstdlib>
#include <exception>
#include <iostream>
#include <sstream>
#include <stdexcept>

#include <entt/entity/registry.hpp>
#include <glm/geometric.hpp>
#include "ecs/components.h"
#include "rendering/render_system.h"
#include "rendering/lighting.h"
#include "rendering/obj_geometry.h"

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

    void objGeometry()
    {
        std::istringstream source{
            "mtllib parts.mtl\n"
            "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
            "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 0 1\n"
            "usemtl casing\nf -4/1/1 -3/2/1 -2/3/1 -1/4/1 # quad\n"
            "usemtl steel\nf 1//1 3//1 4//1\n"};
        const auto mesh = readObj(source);
        require(mesh.positions.size() == 4 && mesh.sections.size() == 2 &&
                mesh.materialLibraries.size() == 1 && mesh.materialLibraries[0] == "parts.mtl",
                "OBJ geometry lost its material references");
        const auto& casing = mesh.sections[0].triangles;
        require(mesh.sections[0].material == "casing" && casing.size() == 6 &&
                casing[0].position == 0 && casing[3].position == 0 && casing[5].position == 3 &&
                casing[5].texcoord == 3 && casing[5].normal == 0,
                "OBJ quad triangulation lost its corner indices");
        require(mesh.sections[1].material == "steel" && mesh.sections[1].triangles.size() == 3 &&
                !mesh.sections[1].triangles[0].texcoord && mesh.sections[1].triangles[0].normal == 0,
                "OBJ face without texture coordinates was decoded incorrectly");
        std::istringstream malformed{"v 0 0 0\nf 1 1 2\n"};
        rejected([&] { readObj(malformed); }, "Out-of-range OBJ index was accepted");
    }
}

int main()
{
    try
    {
        hierarchy();
        visibility();
        objGeometry();
        std::cout << "Mesh hierarchy, scale, parented lights, visibility, and invalid resources passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
