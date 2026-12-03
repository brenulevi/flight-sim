#pragma once

#include <memory>
#include <optional>

#include <glm/vec3.hpp>

class TextureCube;

struct SkyGradientSettings
{
    glm::vec3 zenithColor{0.24f, 0.47f, 0.72f};
    glm::vec3 sunGlow{0.16f, 0.115f, 0.058f};
};

struct SkySettings
{
    // Clear color, or horizon color when a gradient is configured.
    glm::vec3 color{0.0f};
    std::shared_ptr<const TextureCube> skybox;
    float rotationRadians = 0.0f;
    float intensity = 1.0f;
    // A cubemap takes precedence when both are present.
    std::optional<SkyGradientSettings> gradient;
};

struct HeightFogSettings
{
    float baseHeight = 0.0f;
    // Density falls by a factor of e over this rise above the base height.
    float scaleHeight = 300.0f;
    // Optical depth per world unit at the base height.
    float density = 0.00034f;
};

struct FogSettings
{
    bool enabled = false;
    glm::vec3 color{0.0f};
    float start = 0.0f;
    float end = 1000.0f;
    std::optional<HeightFogSettings> height;
};

struct SceneEnvironment
{
    glm::vec3 ambientLight{0.0f};
    SkySettings sky;
    FogSettings fog;

    void validate() const;
};
