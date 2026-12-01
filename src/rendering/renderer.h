#pragma once

#include <memory>
#include <span>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include "lighting.h"

class Material;
class Mesh;
class Shader;

class Renderer
{
public:
    struct RenderObject
    {
        const Mesh& mesh;
        const Material& material;
        glm::mat4 model;
        bool castsShadow = true;
    };

    struct SceneView
    {
        int width;
        int height;
        glm::vec3 clearColor;
        glm::mat4 viewProjection;
        glm::vec3 cameraPosition;
    };

    Renderer();
    ~Renderer();

    void clear();
    void beginFrame(int width, int height, const glm::vec3& clearColor);
    void draw(const Mesh& mesh) const;
    void renderScene(Shader& shader, std::span<const RenderObject> objects,
                     const SceneLighting& lights, const SceneView& view);

private:
    void drawShadowCasters(Shader& shader, std::span<const RenderObject> objects,
                           const glm::mat4& lightViewProjection) const;

    struct ShadowResources;
    std::unique_ptr<ShadowResources> shadows_;
};
