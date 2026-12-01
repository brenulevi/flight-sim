#pragma once

#include <string>
#include <functional>
#include <span>
#include <vector>

#include <entt/entity/registry.hpp>
#include <glm/trigonometric.hpp>

#include "environment.h"
#include "rendering/perspective_camera.h"
#include "rendering/render_queue.h"
#include "rendering/render_view.h"

class Input;
class SceneManager;
class UiCanvas;

struct SceneUpdate
{
    const Input& input;
    float deltaSeconds;
    float elapsedSeconds;
    bool cursorCaptured;
    int inputWidth;
    int inputHeight;
    SceneManager& scenes;
};

class Scene
{
public:
    using RenderSource = std::function<void(RenderQueue&)>;
    using RenderPass = std::function<void(const RenderView&)>;
    using UiLayer = std::function<void(UiCanvas&,const RenderView&)>;

    virtual ~Scene() = default;
    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;

    virtual void update(const SceneUpdate& frame) = 0;
    virtual void onEnter() {}
    virtual void onExit() noexcept {}
    virtual std::string status() const { return {}; }
    virtual bool capturesCursor() const { return false; }

    entt::registry& registry() { return entities_; }
    const entt::registry& registry() const { return entities_; }
    SceneEnvironment& environment() { return environment_; }
    const SceneEnvironment& environment() const { return environment_; }
    PerspectiveCamera& camera() { return camera_; }
    const PerspectiveCamera& camera() const { return camera_; }

    // Register during scene setup. The engine collects ECS meshes automatically,
    // then extra geometry, then effects, then overlays. Hooks borrow scene data.
    void addRenderSource(RenderSource source);
    void addEffectPass(RenderPass pass);
    void addOverlayPass(RenderPass pass);
    void addUiLayer(UiLayer layer);
    std::span<const RenderSource> renderSources() const { return renderSources_; }
    std::span<const RenderPass> effectPasses() const { return effectPasses_; }
    std::span<const RenderPass> overlayPasses() const { return overlayPasses_; }
    std::span<const UiLayer> uiLayers() const { return uiLayers_; }

protected:
    explicit Scene(float verticalFovRadians = glm::radians(45.0f), float nearPlane = 0.1f, float farPlane = 1000.0f);

    // Base storage outlives derived scene systems, including their physics bodies.
    entt::registry entities_;
    SceneEnvironment environment_;

private:
    PerspectiveCamera camera_;
    std::vector<RenderSource> renderSources_;
    std::vector<RenderPass> effectPasses_;
    std::vector<RenderPass> overlayPasses_;
    std::vector<UiLayer> uiLayers_;
};
