#pragma once

#include <array>
#include <string>

#include <entt/entity/registry.hpp>

#include "flight/airplane_mesh.h"
#include "flight/flight_hud.h"
#include "impact_particles.h"
#include "physics/physics_world.h"
#include "rendering/perspective_camera.h"
#include "rendering/shader.h"
#include "rendering/shadow_map.h"
#include "terrain_streamer.h"

class Input;
class Renderer;

class WorldScene
{
public:
    WorldScene();
    void update(const Input& input, float deltaSeconds, bool mouseLook, int inputWidth, int inputHeight);
    void submit(Renderer& renderer, int width, int height);
    std::string status() const;

private:
    void dropCube(const glm::vec3& forward);
    void resetAirplane();
    void handleTerrainImpact();
    void updateFlightControls(const Input& input, float deltaSeconds, const glm::vec2& mouse, int width, int height);
    void updateFreeCamera(const Input& input, float deltaSeconds, const glm::vec2& mouse);
    void updateChaseCamera(float deltaSeconds);
    void drawEntities(const Renderer& renderer, Shader& shader);
    void updateShadows(const Renderer& renderer);

    Shader shader_;
    Shader shadowShader_;
    ShadowMap shadowMap_;
    FlightHud flightHud_;
    ImpactParticles impactParticles_;
    PerspectiveCamera camera_;
    Terrain terrain_;
    TerrainStreamer terrainChunks_;
    Mesh cubeMesh_;
    AirplaneMesh airplaneMesh_;
    entt::registry entities_;
    PhysicsWorld physics_;
    entt::entity cube_ = entt::null;
    entt::entity airplane_ = entt::null;
    std::array<entt::entity, 2> detachedWings_{entt::null, entt::null};
    glm::vec3 position_;
    glm::vec3 crashPoint_{0.0f};
    glm::vec3 shadowCenter_{0.0f};
    glm::mat4 shadowViewProjection_{1.0f};
    bool shadowDirty_ = true;
    bool showWireframe_ = false;
    bool flying_ = true;
    float yaw_ = -0.50f;
    float pitch_ = -0.36f;
    glm::vec3 chaseDirection_{0.0f, 0.0f, -1.0f};
};
