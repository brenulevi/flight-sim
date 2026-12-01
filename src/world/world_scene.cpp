#include "world_scene.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <span>

#include <glm/common.hpp>
#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/geometric.hpp>
#include <glm/mat3x3.hpp>
#include <glm/matrix.hpp>
#include <glm/trigonometric.hpp>

#include "input.h"
#include "flight/flight_model.h"
#include "rendering/renderer.h"
#include "rendering/vertex_buffer_layout.h"

namespace
{
    const glm::vec3 sunDirection = glm::normalize(glm::vec3{-0.72f, 0.55f, -0.42f});
    constexpr int shadowResolution = 2048;
    constexpr float shadowExtent = 480.0f;
    // Shift the map by whole texels so its sampling grid stays fixed as the camera moves.
    constexpr float shadowStep = 64.0f * (2.0f * shadowExtent / shadowResolution);
    constexpr float cubeHalfSize = 4.0f;
    constexpr float cubeMass = 12.0f;
    constexpr glm::vec3 aircraftNose{0.0f, 0.0f, -1.0f};
    constexpr float crashSpeed = 9.0f;
    constexpr float wingMass = 85.0f;
    constexpr std::array aircraftColliders{
        BoxCollider{{0, 0, -0.35f}, {0.52f, 0.45f, 3.34f}},
        BoxCollider{{0, 0.16f, 3.12f}, {1.55f, 0.09f, 0.46f}},
        BoxCollider{{0, 0.49f, 3.17f}, {0.12f, 0.43f, 0.38f}},
        BoxCollider{{0, -0.12f, -0.26f}, {4.35f, 0.12f, 0.68f}},
    };

    glm::vec3 directionFromAngles(float yaw, float pitch)
    {
        return {std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
    }

    glm::vec3 moveAim(const PerspectiveCamera& camera, const glm::vec3& aim, glm::vec2 pixels, int width, int height)
    {
        if (width <= 0 || height <= 0 || pixels == glm::vec2{0.0f})
        {
            return aim;
        }
        const auto projection = camera.projection(static_cast<float>(width) / height);
        const glm::mat3 viewRotation(camera.view());
        auto ray = viewRotation * aim;
        const glm::vec2 offset{2.0f * pixels.x / (width * projection[0][0]),
                               2.0f * pixels.y / (height * projection[1][1])};
        if (ray.z < -0.25f)
        {
            ray += glm::vec3{offset, 0.0f} * -ray.z;
        }
        else
        {
            // Continue steering a target that is already to the side or behind the camera.
            const auto yaw = glm::angleAxis(-std::atan(offset.x), glm::vec3{0, 1, 0});
            const auto pitch = glm::angleAxis(std::atan(offset.y), glm::vec3{1, 0, 0});
            ray = yaw * pitch * ray;
        }
        const auto direction = glm::transpose(viewRotation) * ray;
        const float yaw = std::atan2(direction.x, -direction.z);
        const float pitch = std::clamp(std::atan2(direction.y, std::hypot(direction.x, direction.z)), -1.32f, 1.32f);
        return directionFromAngles(yaw, pitch);
    }

    float keyAxis(const Input& input, int positive, int negative)
    {
        return static_cast<float>(input.key(positive).down) - static_cast<float>(input.key(negative).down);
    }

    Mesh makePhysicsCube()
    {
        constexpr std::array normals{glm::vec3{1, 0, 0}, glm::vec3{-1, 0, 0}, glm::vec3{0, 1, 0},
                                     glm::vec3{0, -1, 0}, glm::vec3{0, 0, 1}, glm::vec3{0, 0, -1}};
        constexpr glm::vec3 color{0.99f, 0.42f, 0.10f};
        std::array<TerrainVertex, 24> vertices;
        std::array<unsigned int, 36> indices;
        for (unsigned int face = 0; face < normals.size(); ++face)
        {
            const auto& normal = normals[face];
            const auto axis = normal.y == 0.0f ? glm::vec3{0, 1, 0} : glm::vec3{1, 0, 0};
            const auto right = glm::cross(axis, normal);
            const auto up = glm::cross(normal, right);
            const unsigned int first = face * 4;
            vertices[first] = {(normal - right - up) * cubeHalfSize, normal, color};
            vertices[first + 1] = {(normal + right - up) * cubeHalfSize, normal, color};
            vertices[first + 2] = {(normal + right + up) * cubeHalfSize, normal, color};
            vertices[first + 3] = {(normal - right + up) * cubeHalfSize, normal, color};
            const std::array faceIndices{first, first + 1, first + 2, first, first + 2, first + 3};
            std::ranges::copy(faceIndices, indices.begin() + face * 6);
        }
        const VertexBufferLayout layout(sizeof(TerrainVertex), {
            {0, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, position)},
            {1, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, normal)},
            {2, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, color)},
        });
        return Mesh(std::as_bytes(std::span(vertices)), indices, layout);
    }
}

WorldScene::WorldScene()
    : shader_(Shader::fromFiles(MINE_FLIGHT_SHADER_DIR "/terrain.vert", MINE_FLIGHT_SHADER_DIR "/terrain.frag")),
      shadowShader_(Shader::fromFiles(MINE_FLIGHT_SHADER_DIR "/shadow.vert", MINE_FLIGHT_SHADER_DIR "/shadow.frag")),
      shadowMap_(ShadowMap::Type::Planar, shadowResolution),
      camera_(glm::radians(64.0f), 1.0f, 1850.0f), terrain_(42617u), terrainChunks_(terrain_),
      cubeMesh_(makePhysicsCube()), physics_(entities_),
      position_(0.0f, terrain_.heightAt(0.0f, 0.0f) + 115.0f, 0.0f)
{
    cube_ = entities_.create();
    entities_.emplace<Transform>(cube_);
    entities_.emplace<MeshInstance>(cube_, cubeMesh_);
    physics_.attachBox(cube_, glm::vec3{cubeHalfSize}, cubeMass);
    dropCube(directionFromAngles(yaw_, pitch_));

    airplane_ = entities_.create();
    entities_.emplace<Transform>(airplane_);
    entities_.emplace<MeshInstance>(airplane_, airplaneMesh_.airframe());
    entities_.emplace<Aircraft>(airplane_).aim = directionFromAngles(yaw_, 0.0f);
    physics_.attachCompound(airplane_, aircraftColliders, Aircraft::mass);
    resetAirplane();
}

void WorldScene::update(const Input& input, float deltaSeconds, bool mouseLook, int inputWidth, int inputHeight)
{
    const glm::vec2 mouse = mouseLook ? glm::vec2(input.cursorDelta()) : glm::vec2{0.0f};
    if (input.key(GLFW_KEY_F3).pressed)
    {
        showWireframe_ = !showWireframe_;
    }
    if (input.key(GLFW_KEY_V).pressed)
    {
        flying_ = !flying_;
        if (flying_)
        {
            chaseDirection_ = entities_.get<Transform>(airplane_).rotation * aircraftNose;
        }
        else
        {
            auto& aircraft = entities_.get<Aircraft>(airplane_);
            aircraft.aim = aircraft.steeringDirection(entities_.get<Transform>(airplane_).rotation);
            aircraft.keyboardSteering = false;
            aircraft.manualPitch = 0.0f;
            aircraft.manualRoll = 0.0f;
            position_ = camera_.position();
            yaw_ = std::atan2(chaseDirection_.x, -chaseDirection_.z);
            pitch_ = std::asin(std::clamp(chaseDirection_.y, -1.0f, 1.0f));
        }
    }
    if (flying_)
    {
        updateFlightControls(input, deltaSeconds, mouse, inputWidth, inputHeight);
    }
    else
    {
        updateFreeCamera(input, deltaSeconds, mouse);
    }

    const bool bodiesMoved = physics_.update(deltaSeconds, terrain_, [this](float seconds) {
        impactParticles_.step(seconds, terrain_);
        auto aircraft = entities_.view<Aircraft>();
        for (const auto entity : aircraft)
        {
            stepAircraft(physics_, entity, aircraft.get<Aircraft>(entity), seconds);
        }
    }, [this] { handleTerrainImpact(); });
    if (flying_)
    {
        updateChaseCamera(deltaSeconds);
    }
    const auto& eye = camera_.position();
    shadowDirty_ |= terrainChunks_.update(Terrain::chunkAt(eye.x, eye.z)) || bodiesMoved;
}

void WorldScene::updateFlightControls(const Input& input, float deltaSeconds, const glm::vec2& mouse,
                                      int width, int height)
{
    if (input.key(GLFW_KEY_R).pressed)
    {
        resetAirplane();
    }
    auto& airplane = entities_.get<Aircraft>(airplane_);
    if (airplane.crashed)
    {
        return;
    }
    airplane.manualRoll = keyAxis(input, GLFW_KEY_D, GLFW_KEY_A);
    airplane.manualPitch = keyAxis(input, GLFW_KEY_S, GLFW_KEY_W);
    const bool wasKeyboardSteering = airplane.keyboardSteering;
    airplane.keyboardSteering = input.key(GLFW_KEY_A).down || input.key(GLFW_KEY_D).down ||
                                input.key(GLFW_KEY_W).down || input.key(GLFW_KEY_S).down;
    if (!airplane.keyboardSteering && wasKeyboardSteering)
    {
        // Keep the nose direction at release. This frame may contain mouse motion from before release.
        airplane.aim = entities_.get<Transform>(airplane_).rotation * aircraftNose;
    }
    else if (!airplane.keyboardSteering)
    {
        const glm::vec2 arrows{keyAxis(input, GLFW_KEY_RIGHT, GLFW_KEY_LEFT), keyAxis(input, GLFW_KEY_UP, GLFW_KEY_DOWN)};
        const auto pixels = glm::vec2{mouse.x, -mouse.y} + arrows * (0.7f * height * deltaSeconds);
        airplane.aim = moveAim(camera_, airplane.aim, pixels, width, height);
    }
    const bool increaseThrottle = input.key(GLFW_KEY_LEFT_SHIFT).down || input.key(GLFW_KEY_RIGHT_SHIFT).down;
    const bool decreaseThrottle = input.key(GLFW_KEY_LEFT_CONTROL).down || input.key(GLFW_KEY_RIGHT_CONTROL).down;
    const float throttleInput = static_cast<float>(increaseThrottle) - static_cast<float>(decreaseThrottle);
    airplane.throttle = std::clamp(airplane.throttle + throttleInput * 0.65f * deltaSeconds, 0.0f, 1.0f);
    if (input.key(GLFW_KEY_X).pressed)
    {
        airplane.throttle = 0.0f;
    }
}

void WorldScene::updateFreeCamera(const Input& input, float deltaSeconds, const glm::vec2& mouse)
{
    constexpr float turnRate = 1.5f;
    constexpr float sensitivity = 0.0025f;
    yaw_ += keyAxis(input, GLFW_KEY_RIGHT, GLFW_KEY_LEFT) * turnRate * deltaSeconds + mouse.x * sensitivity;
    pitch_ = std::clamp(pitch_ + keyAxis(input, GLFW_KEY_UP, GLFW_KEY_DOWN) * turnRate * deltaSeconds -
                       mouse.y * sensitivity, -1.45f, 1.45f);

    const auto forward = directionFromAngles(yaw_, pitch_);
    const glm::vec3 right{std::cos(yaw_), 0.0f, std::sin(yaw_)};
    const glm::vec3 up{0, 1, 0};
    const glm::vec3 travel = forward * keyAxis(input, GLFW_KEY_W, GLFW_KEY_S) +
                             right * keyAxis(input, GLFW_KEY_D, GLFW_KEY_A) +
                             up * keyAxis(input, GLFW_KEY_SPACE, GLFW_KEY_LEFT_CONTROL);
    const float speed = input.key(GLFW_KEY_LEFT_SHIFT).down ? 260.0f : 85.0f;
    position_ += travel * (speed * deltaSeconds / std::max(1.0f, glm::length(travel)));
    position_.y = std::max(position_.y, terrain_.heightAt(position_.x, position_.z) + 6.0f);
    camera_.lookAt(position_, position_ + forward);
    if (input.key(GLFW_KEY_R).pressed)
    {
        dropCube(forward);
    }
}

void WorldScene::resetAirplane()
{
    const auto& pose = entities_.get<Transform>(airplane_);
    auto position = pose.position;
    position.y = terrain_.heightAt(position.x, position.z) + 380.0f;
    auto& airplane = entities_.get<Aircraft>(airplane_);
    const auto aim = airplane.steeringDirection(pose.rotation);
    const float heading = std::atan2(aim.x, -aim.z);
    if (airplane.crashed)
    {
        for (auto& wing : detachedWings_)
        {
            entities_.destroy(wing);
            wing = entt::null;
        }
        physics_.detachBody(airplane_);
        physics_.attachCompound(airplane_, aircraftColliders, Aircraft::mass);
    }
    airplane = Aircraft{};
    airplane.aim = directionFromAngles(heading, 0.0f);
    const auto yaw = glm::angleAxis(-heading, glm::vec3{0, 1, 0});
    const auto trim = glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0});
    physics_.resetBody(airplane_, {position, yaw * trim}, airplane.aim * 55.0f, glm::vec3{0.0f});
    physics_.watchTerrainImpacts(airplane_);
    airplane.telemetry.airspeed = 55.0f;
    airplane.telemetry.track = airplane.aim;
    chaseDirection_ = airplane.aim;
    updateChaseCamera(0.0f);
    shadowDirty_ = true;
}

void WorldScene::handleTerrainImpact()
{
    const auto impact = physics_.takeTerrainImpact();
    if (!impact || impact->closingSpeed < crashSpeed)
    {
        return;
    }
    auto& aircraft = entities_.get<Aircraft>(airplane_);
    const auto body = physics_.bodyState(airplane_);
    aircraft.aim = aircraft.steeringDirection(body.transform.rotation);
    aircraft.keyboardSteering = false;
    aircraft.crashed = true;
    aircraft.enginePower = 0.0f;
    aircraft.throttle = 0.0f;
    aircraft.surfaces = {};

    crashPoint_ = impact->point;
    const auto affected = terrain_.carveCrater(impact->point, impact->normal, impact->velocity);
    physics_.refreshTerrain(terrain_, affected);
    terrainChunks_.refresh(affected);
    impactParticles_.emit(*impact);

    physics_.detachBody(airplane_);
    entities_.get<Transform>(airplane_) = body.transform;
    physics_.attachCompound(airplane_, std::span(aircraftColliders).first<3>(), Aircraft::mass - 2.0f * wingMass);
    physics_.resetBody(airplane_, body.transform, body.linearVelocity, body.angularVelocity);

    for (std::size_t i = 0; i < detachedWings_.size(); ++i)
    {
        const float side = i == 0 ? -1.0f : 1.0f;
        const auto outward = body.transform.rotation * glm::vec3{side, 0, 0};
        const auto offset = body.transform.rotation * AirplaneMesh::wingCenters[i];
        const Transform pose{body.transform.position + offset + 0.30f * outward + 0.25f * impact->normal,
                             body.transform.rotation};
        const auto velocity = body.linearVelocity + glm::cross(body.angularVelocity, offset) +
                              2.5f * outward + 1.5f * impact->normal;
        const auto spin = body.angularVelocity + body.transform.rotation * glm::vec3{0.5f, 0.8f * side, side};
        const auto wing = entities_.create();
        detachedWings_[i] = wing;
        entities_.emplace<Transform>(wing, pose);
        entities_.emplace<MeshInstance>(wing, airplaneMesh_.wing(i));
        physics_.attachBox(wing, {1.91f, 0.12f, 0.88f}, wingMass);
        physics_.resetBody(wing, pose, velocity, spin);
    }
    shadowDirty_ = true;
}

void WorldScene::updateChaseCamera(float deltaSeconds)
{
    const auto& pose = entities_.get<Transform>(airplane_);
    if (entities_.get<Aircraft>(airplane_).crashed)
    {
        const float heading = std::atan2(chaseDirection_.x, -chaseDirection_.z);
        const auto toImpact = crashPoint_ - pose.position;
        const float separation = glm::length(toImpact);
        const float impactWeight = 1.0f - glm::smoothstep(22.0f, 55.0f, separation);
        const auto target = pose.position + toImpact * (0.5f * impactWeight);
        const float pullBack = 0.32f * separation * impactWeight;
        auto eye = target - directionFromAngles(heading, 0.0f) * (31.0f + pullBack) + glm::vec3{0, 16.0f, 0};
        eye.y = std::max(eye.y, terrain_.heightAt(eye.x, eye.z) + 3.0f);
        camera_.lookAt(eye, target);
        return;
    }
    const auto nose = pose.rotation * aircraftNose;
    const float heading = std::atan2(nose.x, -nose.z);
    const float elevation = std::asin(std::clamp(nose.y, -1.0f, 1.0f));
    const auto wantedDirection = directionFromAngles(heading, std::clamp(elevation, -0.7f, 0.7f));
    const auto blended = glm::mix(chaseDirection_, wantedDirection, 1.0f - std::exp(-deltaSeconds * 7.5f));
    chaseDirection_ = glm::dot(blended, blended) > 0.01f ? glm::normalize(blended) : wantedDirection;
    auto eye = pose.position - chaseDirection_ * 26.0f + glm::vec3{0, 7.0f, 0};
    eye.y = std::max(eye.y, terrain_.heightAt(eye.x, eye.z) + 3.0f);
    camera_.lookAt(eye, pose.position + chaseDirection_ * 19.0f);
}

void WorldScene::dropCube(const glm::vec3& forward)
{
    auto center = position_ + forward * 155.0f;
    const float surface = terrain_.heightAt(center.x, center.z);
    center.y = std::max(center.y, surface + cubeHalfSize + 25.0f);
    const auto direction = glm::normalize(glm::vec3{forward.x, 0, forward.z});
    const auto tilt = glm::angleAxis(0.32f, glm::normalize(glm::vec3{1.0f, 0.0f, -0.6f}));
    physics_.resetBody(cube_, {center, tilt}, direction * 2.0f, {0.22f, 0.35f, -0.15f});
    shadowDirty_ = true;
}

void WorldScene::drawEntities(const Renderer& renderer, Shader& shader)
{
    const auto view = entities_.view<const Transform, const MeshInstance>();
    for (const auto entity : view)
    {
        const auto& [transform, instance] = view.get(entity);
        const auto model = glm::translate(glm::mat4{1.0f}, transform.position) * glm::mat4_cast(transform.rotation);
        shader.setMat4("model", model);
        renderer.draw(instance.mesh);
        if (const auto* aircraft = entities_.try_get<const Aircraft>(entity))
        {
            airplaneMesh_.drawSurfaces(renderer, shader, model, aircraft->surfaces, !aircraft->crashed);
        }
        else if (entity == detachedWings_[0] || entity == detachedWings_[1])
        {
            airplaneMesh_.drawWingSurface(renderer, shader, model, entity == detachedWings_[0] ? 0 : 1, 0.0f);
        }
    }
}

void WorldScene::updateShadows(const Renderer& renderer)
{
    constexpr float depthExtent = 850.0f;
    static const auto lightView = glm::lookAtRH(sunDirection * depthExtent * 2.0f, glm::vec3{0.0f},
                                                glm::vec3{0.0f, 1.0f, 0.0f});
    // Track local terrain elevation so mountain slopes fit even when the plane is low in a valley.
    const auto& eye = camera_.position();
    const float terrainCenter = terrain_.heightAt(eye.x, eye.z) + 100.0f;
    const glm::vec3 lightPosition(lightView * glm::vec4{eye.x, terrainCenter, eye.z, 1.0f});
    const glm::vec3 center = glm::round(lightPosition / shadowStep) * shadowStep;
    if (!shadowDirty_ && center == shadowCenter_)
    {
        return;
    }

    shadowViewProjection_ = glm::orthoRH_NO(center.x - shadowExtent, center.x + shadowExtent,
                                            center.y - shadowExtent, center.y + shadowExtent,
                                            -center.z - depthExtent, -center.z + depthExtent) * lightView;
    GLint framebuffer = 0;
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &framebuffer);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.5f, 2.0f);
    shadowMap_.beginPass();
    shadowShader_.use();
    shadowShader_.setMat4("model", glm::mat4{1.0f});
    shadowShader_.setMat4("lightViewProjection", shadowViewProjection_);
    // Cull against the light's view so terrain outside the camera can still cast shadows.
    terrainChunks_.drawVisible(renderer, shadowViewProjection_);
    drawEntities(renderer, shadowShader_);
    glDisable(GL_POLYGON_OFFSET_FILL);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(framebuffer));

    shadowCenter_ = center;
    shadowDirty_ = false;
}

void WorldScene::submit(Renderer& renderer, int width, int height)
{
    constexpr glm::vec3 sky{0.62f, 0.76f, 0.87f};
    constexpr float fogEnd = Terrain::chunkSize * TerrainStreamer::viewRadius;
    const auto projection = camera_.projection(static_cast<float>(width) / height);
    const auto viewProjection = projection * camera_.view();
    updateShadows(renderer);
    renderer.beginFrame(width, height, sky);
    shader_.use();
    shader_.setMat4("viewProjection", viewProjection);
    shader_.setMat4("lightViewProjection", shadowViewProjection_);
    shader_.setMat4("model", glm::mat4{1.0f});
    shader_.setVec3("cameraPosition", camera_.position());
    shader_.setVec3("sunDirection", sunDirection);
    shader_.setVec3("skyColor", sky);
    shader_.setFloat("fogStart", fogEnd * 0.55f);
    shader_.setFloat("fogEnd", fogEnd);
    shader_.setInt("sunShadowMap", 0);
    shader_.setInt("showWireframe", 0);
    shadowMap_.bind(0);
    terrainChunks_.drawVisible(renderer, viewProjection);

    if (showWireframe_)
    {
        shader_.setInt("showWireframe", 1);
        shader_.setFloat("chunkSize", Terrain::chunkSize);
        glDepthMask(GL_FALSE);
        glEnable(GL_POLYGON_OFFSET_LINE);
        glPolygonOffset(-1.0f, -1.0f);
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        terrainChunks_.drawVisible(renderer, viewProjection);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        glDisable(GL_POLYGON_OFFSET_LINE);
        glDepthMask(GL_TRUE);
        shader_.setInt("showWireframe", 0);
    }
    drawEntities(renderer, shader_);
    impactParticles_.draw(viewProjection, projection);
    if (flying_)
    {
        const auto& [airplane, pose] = entities_.get<Aircraft, Transform>(airplane_);
        const float altitude = pose.position.y - terrain_.heightAt(pose.position.x, pose.position.z);
        flightHud_.draw(viewProjection, width, height, airplane, pose.rotation, altitude);
    }
}

std::string WorldScene::status() const
{
    if (!flying_)
    {
        return "MineFlight | Free camera | V Fly | R Drop cube";
    }
    const auto& [airplane, pose] = entities_.get<Aircraft, Transform>(airplane_);
    if (airplane.crashed)
    {
        return "MineFlight | CRASHED | R Restart flight | V Free camera";
    }
    const auto& telemetry = airplane.telemetry;
    const float altitude = pose.position.y - terrain_.heightAt(pose.position.x, pose.position.z);
    char text[176];
    std::snprintf(text, sizeof(text), "MineFlight | %.0f km/h | %.0f m AGL | %+.1f m/s | Throttle %.0f%% | AoA %+.1f | %+.1f G%s",
                  telemetry.airspeed * 3.6f, altitude, telemetry.verticalSpeed, airplane.throttle * 100.0f,
                  glm::degrees(telemetry.angleOfAttack), telemetry.loadFactor, telemetry.stalled ? " | STALL" : "");
    return text;
}
