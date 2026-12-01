#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>

#include <entt/entity/registry.hpp>
#include <glm/geometric.hpp>

#include "ecs/components.h"
#include "rendering/lighting.h"

namespace
{
    void require(bool condition, const char* message)
    {
        if (!condition) throw std::runtime_error(message);
    }

    bool near(const glm::vec3& first, const glm::vec3& second)
    {
        return glm::length(first - second) < 0.0001f;
    }

    void requireRejected(const entt::registry& entities, const char* message)
    {
        try
        {
            collectSceneLighting(entities);
        }
        catch (const std::runtime_error&)
        {
            return;
        }
        throw std::runtime_error(message);
    }

    void transformedLights()
    {
        entt::registry entities;
        auto lights = collectSceneLighting(entities);
        require(near(lights.directional.color, glm::vec3{0}) &&
                near(lights.spot.color, glm::vec3{0}) && near(lights.point.color, glm::vec3{0}),
                "Empty registry introduces light");
        require(std::isfinite(glm::length(lights.directional.direction)) && lights.directional.shadowExtent > 0.1f &&
                glm::length(lights.spot.direction) > 0.9f && lights.spot.range > 0.1f && lights.point.range > 0.1f,
                "Absent lights leave invalid shadow settings");

        const auto sun = entities.create();
        const auto rotation = glm::angleAxis(glm::radians(90.0f), glm::vec3{0, 1, 0});
        entities.emplace<Transform>(sun, Transform{{1, 2, 3}, rotation});
        entities.emplace<DirectionalLightComponent>(sun, glm::vec3{0.5f, 0.6f, 0.7f}, 480.0f);
        const auto point = entities.create();
        entities.emplace<Transform>(point, Transform{{4, 5, 6}});
        entities.emplace<PointLightComponent>(point, glm::vec3{2, 3, 4}, 15.0f);
        const auto spot = entities.create();
        entities.emplace<Transform>(spot, Transform{{7, 8, 9}, rotation});
        entities.emplace<SpotLightComponent>(spot, glm::vec3{3, 2, 1}, glm::radians(10.0f), glm::radians(30.0f), 20.0f);

        lights = collectSceneLighting(entities);
        require(near(lights.directional.direction, {-1, 0, 0}) &&
                near(lights.directional.shadowCenter, {1, 2, 3}) && lights.directional.shadowExtent == 480.0f &&
                near(lights.directional.color, {0.5f, 0.6f, 0.7f}), "Directional light lost component or transform data");
        require(near(lights.point.position, {4, 5, 6}) && near(lights.point.color, {2, 3, 4}) &&
                lights.point.range == 15.0f, "Point light lost component or transform data");
        require(near(lights.spot.position, {7, 8, 9}) && near(lights.spot.direction, {-1, 0, 0}) &&
                near(lights.spot.color, {3, 2, 1}) && lights.spot.range == 20.0f &&
                lights.spot.innerAngleRadians == glm::radians(10.0f) &&
                lights.spot.outerAngleRadians == glm::radians(30.0f), "Spot light lost component or transform data");

        entities.get<Transform>(point).position = {9, 4, 2};
        entities.get<Transform>(sun).rotation = glm::quat{1, 0, 0, 0};
        lights = collectSceneLighting(entities);
        require(near(lights.point.position, {9, 4, 2}) && near(lights.directional.direction, {0, 0, -1}),
                "Transform edits did not reach renderer data");
        entities.destroy(point);
        require(near(collectSceneLighting(entities).point.color, glm::vec3{0}), "Destroyed point light still contributes");

        const auto secondSun = entities.create();
        entities.emplace<Transform>(secondSun);
        entities.emplace<DirectionalLightComponent>(secondSun);
        requireRejected(entities, "Multiple directional lights were silently discarded");
        entities.destroy(secondSun);
        entities.remove<Transform>(spot);
        requireRejected(entities, "Spot light without Transform was silently ignored");
        entities.emplace<Transform>(spot);
        entities.get<SpotLightComponent>(spot).range = 0.0f;
        requireRejected(entities, "Invalid shadow range was accepted");
        entities.get<SpotLightComponent>(spot).range = 20.0f;
        entities.get<SpotLightComponent>(spot).innerAngleRadians = glm::radians(40.0f);
        requireRejected(entities, "Reversed spotlight cone was accepted");
    }
}

int main()
{
    try
    {
        transformedLights();
        std::cout << "ECS lighting extraction, transform edits, removal, and validation passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
