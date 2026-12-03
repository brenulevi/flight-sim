#pragma once

#include <memory>
#include <span>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include "lighting.h"
#include "render_queue.h"
#include "render_view.h"

class Material;
class Mesh;
class Shader;
class Scene;
class UiCanvas;
class UiRenderer;
class ParticleRenderer;
struct SceneEnvironment;

class Renderer
{
public:
    using SceneView = RenderView;

    Renderer();
    ~Renderer();

    void clear();
    void beginFrame(int width, int height, const glm::vec3& clearColor);
    void beginScene(const SceneEnvironment& environment, const SceneView& view,
                    const glm::vec3& towardSun = {0, 1, 0});
    // Sets common ambient/fog uniforms on a compatible, currently active shader.
    void applyEnvironment(Shader& shader, const SceneEnvironment& environment,
                          const glm::vec3& towardSun = {0, 1, 0}) const;
    void draw(const Mesh& mesh) const;
    // Standard scene rendering is owned by the engine, including registered passes.
    void renderScene(Scene& scene, int width, int height);
    void renderParticles(const entt::registry& entities, const RenderView& view);
    void renderUi(const UiCanvas& canvas);
    void renderScene(std::span<const RenderItem> objects,
                     const SceneLighting& lights, const SceneEnvironment& environment, const SceneView& view);

private:
    RenderQueue sceneQueue_;
    void drawShadowCasters(Shader& shader, std::span<const RenderItem> objects,
                           const glm::mat4& lightViewProjection) const;

    struct ShadowResources;
    std::unique_ptr<ShadowResources> shadows_;
    struct SkyResources;
    std::unique_ptr<SkyResources> sky_;
    struct WireframeResources;
    std::unique_ptr<WireframeResources> wireframe_;
    std::unique_ptr<ParticleRenderer> particles_;
    std::unique_ptr<UiRenderer> ui_;
};
