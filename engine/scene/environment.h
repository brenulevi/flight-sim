#pragma once

#include <memory>

#include <glm/vec3.hpp>

class TextureCube;

struct SkySettings
{
    glm::vec3 color{0.0f};
    // An optional cubemap replaces the solid background color.
    std::shared_ptr<const TextureCube> skybox;
    float rotationRadians = 0.0f;
    float intensity = 1.0f;
};

struct FogSettings
{
    bool enabled = false;
    glm::vec3 color{0.0f};
    float start = 0.0f;
    float end = 1000.0f;
};

struct SceneEnvironment
{
    glm::vec3 ambientLight{0.0f};
    SkySettings sky;
    FogSettings fog;

    void validate() const;
};
