#include "sandbox_scene.h"
#include "scene_ids.h"
#include "scene/scene_manager.h"
#include "platform/input.h"

#include <array>
#include <cstddef>
#include <memory>
#include <span>

#include <glm/ext/matrix_transform.hpp>
#include <glm/trigonometric.hpp>
#include <glm/vec2.hpp>

#include "rendering/material.h"
#include "rendering/mesh.h"
#include "rendering/shader.h"
#include "ecs/components.h"
#include "rendering/texture_2d.h"
#include "rendering/vertex_buffer_layout.h"

namespace
{
    struct Vertex
    {
        glm::vec3 position;
        glm::vec3 normal;
        glm::vec2 uv;
    };

    struct CubeFace
    {
        glm::vec3 normal;
        glm::vec3 right;
        glm::vec3 up;
    };

    std::shared_ptr<const Mesh> makeMesh(std::span<const Vertex> vertices, std::span<const unsigned int> indices)
    {
        const VertexBufferLayout layout(sizeof(Vertex), {
            {0, 3, GL_FLOAT, GL_FALSE, offsetof(Vertex, position)},
            {1, 3, GL_FLOAT, GL_FALSE, offsetof(Vertex, normal)},
            {2, 2, GL_FLOAT, GL_FALSE, offsetof(Vertex, uv)},
        });
        return std::make_shared<Mesh>(std::as_bytes(vertices), indices, layout);
    }

    std::shared_ptr<const Mesh> makeCube()
    {
        constexpr std::array<CubeFace, 6> faces{{
            {{1, 0, 0}, {0, 0, -1}, {0, 1, 0}},
            {{-1, 0, 0}, {0, 0, 1}, {0, 1, 0}},
            {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}},
            {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}},
            {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}},
            {{0, 0, -1}, {-1, 0, 0}, {0, 1, 0}},
        }};
        constexpr std::array<glm::vec2, 4> corners{{{0, 0}, {1, 0}, {1, 1}, {0, 1}}};
        constexpr std::array<unsigned int, 6> faceIndices{0, 1, 2, 0, 2, 3};

        std::array<Vertex, faces.size() * corners.size()> vertices;
        std::array<unsigned int, faces.size() * faceIndices.size()> indices;
        for (std::size_t faceIndex = 0; faceIndex < faces.size(); ++faceIndex)
        {
            const auto& face = faces[faceIndex];
            const auto firstVertex = static_cast<unsigned int>(faceIndex * corners.size());
            for (std::size_t i = 0; i < corners.size(); ++i)
            {
                const glm::vec2 uv = corners[i];
                const glm::vec3 position = 0.5f * face.normal + (uv.x - 0.5f) * face.right +
                                           (uv.y - 0.5f) * face.up;
                vertices[firstVertex + i] = {position, face.normal, uv};
            }
            for (std::size_t i = 0; i < faceIndices.size(); ++i)
            {
                indices[faceIndex * faceIndices.size() + i] = firstVertex + faceIndices[i];
            }
        }

        return makeMesh(vertices, indices);
    }

    std::shared_ptr<const Mesh> makeFloor()
    {
        constexpr float height = -0.65f;
        constexpr glm::vec3 normal{0, 1, 0};
        constexpr std::array<Vertex, 4> vertices{{
            {{-4, height, 4}, normal, {0, 0}},
            {{4, height, 4}, normal, {1, 0}},
            {{4, height, -4}, normal, {1, 1}},
            {{-4, height, -4}, normal, {0, 1}},
        }};
        constexpr std::array<unsigned int, 6> indices{0, 1, 2, 0, 2, 3};
        return makeMesh(vertices, indices);
    }

    std::shared_ptr<Material> makeCubeMaterial(const std::shared_ptr<Shader>& shader)
    {
        constexpr int mapSize = 32;
        constexpr int tileSize = 8;
        std::array<unsigned char, mapSize * mapSize * 4> diffusePixels;
        std::array<unsigned char, mapSize * mapSize * 4> specularPixels;
        for (int y = 0; y < mapSize; ++y)
        {
            for (int x = 0; x < mapSize; ++x)
            {
                const bool lightTile = (x / tileSize + y / tileSize) % 2 == 0;
                const auto offset = static_cast<std::size_t>((y * mapSize + x) * 4);
                diffusePixels[offset] = lightTile ? 61 : 26;
                diffusePixels[offset + 1] = lightTile ? 165 : 90;
                diffusePixels[offset + 2] = lightTile ? 181 : 121;
                diffusePixels[offset + 3] = 255;

                const unsigned char reflectance = lightTile ? 160 : 24;
                specularPixels[offset] = reflectance;
                specularPixels[offset + 1] = reflectance;
                specularPixels[offset + 2] = reflectance;
                specularPixels[offset + 3] = 255;
            }
        }

        return std::make_shared<Material>(shader, std::make_shared<Texture2D>(mapSize, mapSize, diffusePixels),
                        std::make_shared<Texture2D>(mapSize, mapSize, specularPixels));
    }

    std::shared_ptr<Material> makeFloorMaterial(const std::shared_ptr<Shader>& shader)
    {
        // The sandbox material reads the grayscale values as specular intensity.
        return std::make_shared<Material>(shader, std::make_shared<Texture2D>(MINE_FLIGHT_TEXTURE_DIR "/wood_0066_color_1k.jpg"),
                        std::make_shared<Texture2D>(MINE_FLIGHT_TEXTURE_DIR "/wood_0066_roughness_1k.jpg"));
    }
}

SandboxScene::SandboxScene() : Scene(glm::radians(45.0f), 0.1f, 100.0f)
{
    auto shader = std::make_shared<Shader>(Shader::fromFiles(MINE_FLIGHT_SHADER_DIR "/sandbox.vert",
                                                          MINE_FLIGHT_SHADER_DIR "/sandbox.frag"));
    cube_ = entities_.create();
    entities_.emplace<Transform>(cube_);
    entities_.emplace<MeshRenderer>(cube_, makeCube(), makeCubeMaterial(shader));
    const auto floor = entities_.create();
    entities_.emplace<Transform>(floor);
    entities_.emplace<MeshRenderer>(floor, makeFloor(), makeFloorMaterial(shader), true, false);
    camera().lookAt({2.9f, 2.3f, 4.1f}, {0.0f, -0.30f, 0.0f});

    environment_.ambientLight = {0.22f, 0.24f, 0.27f};
    environment_.sky.color = {0.035f, 0.050f, 0.075f};

    const auto directional = entities_.create();
    entities_.emplace<Transform>(directional, Transform{{0, -0.45f, 0},
        glm::quatLookAtRH(glm::normalize(glm::vec3{0.7f, -1.0f, 0.45f}), glm::vec3{0, 1, 0})});
    entities_.emplace<DirectionalLightComponent>(directional, glm::vec3{0.52f, 0.61f, 0.73f}, 5.0f);

    const glm::vec3 spotPosition{2.4f, 3.1f, 1.5f};
    const auto spot = entities_.create();
    entities_.emplace<Transform>(spot, Transform{spotPosition,
        glm::quatLookAtRH(glm::normalize(-spotPosition), glm::vec3{0, 1, 0})});
    entities_.emplace<SpotLightComponent>(spot, glm::vec3{2.35f, 1.51f, 0.88f},
        glm::radians(13.0f), glm::radians(25.0f), 9.0f);

    const auto point = entities_.create();
    entities_.emplace<Transform>(point, Transform{{-1.9f, 1.35f, 0.85f}});
    entities_.emplace<PointLightComponent>(point, glm::vec3{0.48f, 1.03f, 1.72f}, 6.0f);
}

void SandboxScene::update(const SceneUpdate& frame)
{
    if (frame.input.key(GLFW_KEY_F1).pressed)
    {
        frame.scenes.requestScene(mainMenuSceneId);
        return;
    }
    if (frame.input.key(GLFW_KEY_F2).pressed)
    {
        frame.scenes.requestScene(flightSceneId);
        return;
    }
    entities_.get<Transform>(cube_).rotation = glm::angleAxis(frame.elapsedSeconds * 0.55f, glm::vec3{0, 1, 0});
}
