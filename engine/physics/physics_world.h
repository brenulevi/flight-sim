#pragma once

#include <memory>
#include <functional>
#include <limits>
#include <optional>
#include <span>
#include <glm/mat3x3.hpp>
#include <vector>

#include <entt/entity/fwd.hpp>

#include "ecs/components.h"

struct BodyState
{
    Transform transform;
    glm::vec3 linearVelocity;
    glm::vec3 angularVelocity;
    glm::vec3 centerOfMass{0.0f}; // Local offset from the entity origin.
};

struct BoxCollider
{
    glm::vec3 center;
    glm::vec3 halfExtents;
    float density = 1000.0f;
    glm::quat rotation{1, 0, 0, 0};
};

struct BodyProperties
{
    float friction = 0.65f;
    float restitution = 0.35f;
    float damping = 0.05f;
    bool reportDynamicImpacts = false;
};

// Overrides the combined material of contacts between one dynamic body and static geometry.
// A sensor contact is detected but produces no solver response for that step.
struct StaticContactResponse
{
    float friction = 0.65f;
    float restitution = 0.0f;
    bool sensor = false;
    // Contacts closing faster than this become sensors (the caller resolves them itself).
    float rigidClosingSpeedLimit = std::numeric_limits<float>::infinity();
};

struct MassProperties
{
    float inverseMass = 0.0f;
    glm::mat3 inverseInertia{0.0f}; // World space, about the center of mass.
};

struct StaticImpact
{
    glm::vec3 point;
    glm::vec3 normal;
    float closingSpeed;
    glm::vec3 velocity;
};

struct DynamicImpact
{
    entt::entity first;
    entt::entity second;
    glm::vec3 firstLocalPoint; // Relative to the entity origin.
    glm::vec3 secondLocalPoint;
    glm::vec3 point;
    glm::vec3 normal; // From first to second.
    float closingSpeed;
    float energy; // Normal contact energy in joules.
};

class PhysicsWorld
{
public:
    static constexpr float fixedStep = 1.0f / 120.0f;
    static constexpr int maxStepsPerUpdate = 8;
    explicit PhysicsWorld(entt::registry& registry);
    ~PhysicsWorld();

    void attachBox(entt::entity entity, const glm::vec3& halfExtents, float mass,
                   const BodyProperties& properties = {});
    void attachCompound(entt::entity entity, std::span<const BoxCollider> boxes, float mass,
                        const BodyProperties& properties = {});
    // Preserves entity pose and the rigid velocity field while changing shape, COM and inertia.
    // Call between physics steps, never from a contact callback.
    void replaceCompound(entt::entity entity, std::span<const BoxCollider> boxes, float mass);
    // Scale a dynamic body's inertia with its mass while keeping its shape and center of mass.
    void setBodyMass(entt::entity entity, float mass);
    // Vertices are local to the entity's Transform. Destroying the entity removes its collider.
    void attachStaticMesh(entt::entity entity, std::span<const glm::vec3> vertices,
                          std::span<const unsigned int> indices, const BodyProperties& properties = {});
    void detachBody(entt::entity entity);
    // Retains the strongest closing contact (new or persistent) against static geometry until taken.
    void watchStaticImpacts(entt::entity entity);
    std::optional<StaticImpact> takeStaticImpact();
    // In the after-step callback, one strongest contact per pair of opted-in bodies.
    std::span<const DynamicImpact> dynamicImpacts() const;
    // Persistent until changed or the body is destroyed. Safe to change between steps.
    void setStaticContactResponse(entt::entity entity, const StaticContactResponse& response);
    void clearStaticContactResponse(entt::entity entity);
    MassProperties massProperties(entt::entity entity) const;
    void setVelocity(entt::entity entity, const glm::vec3& linearVelocity, const glm::vec3& angularVelocity);
    std::vector<glm::vec3> dynamicBodyPositions() const;
    void activateBodies(const glm::vec3& minimum, const glm::vec3& maximum);
    void resetBody(entt::entity entity, const Transform& transform, const glm::vec3& linearVelocity,
                   const glm::vec3& angularVelocity);
    BodyState bodyState(entt::entity entity) const;
    void applyForceAndTorque(entt::entity entity, const glm::vec3& force, const glm::vec3& torque);
    bool update(float deltaSeconds, const std::function<void(float)>& beforeStep = {},
                const std::function<void()>& afterStep = {});

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
