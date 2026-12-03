#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/MotionProperties.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include "physics_world.h"
#include "frame_trace.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <stdexcept>
#include <utility>
#include <vector>

#include <entt/entity/registry.hpp>

namespace
{
    constexpr float physicsStep = PhysicsWorld::fixedStep;
    constexpr JPH::ObjectLayer stationary = 0;
    constexpr JPH::ObjectLayer moving = 1;

    struct JoltRuntime
    {
        JoltRuntime()
        {
            JPH::RegisterDefaultAllocator();
            static JPH::Factory factory;
            JPH::Factory::sInstance = &factory;
            JPH::RegisterTypes();
        }

        ~JoltRuntime()
        {
            JPH::UnregisterTypes();
            JPH::Factory::sInstance = nullptr;
        }
    };

    class CollisionLayers final : public JPH::BroadPhaseLayerInterface,
                                  public JPH::ObjectLayerPairFilter,
                                  public JPH::ObjectVsBroadPhaseLayerFilter
    {
    public:
        JPH::uint GetNumBroadPhaseLayers() const override { return 2; }

        JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override
        {
            return JPH::BroadPhaseLayer(static_cast<JPH::BroadPhaseLayer::Type>(layer));
        }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
        const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override
        {
            return layer.GetValue() == moving ? "Moving" : "Stationary";
        }
#endif

        bool ShouldCollide(JPH::ObjectLayer first, JPH::ObjectLayer second) const override
        {
            return first == moving || second == moving;
        }

        bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broadPhaseLayer) const override
        {
            return ShouldCollide(layer, static_cast<JPH::ObjectLayer>(broadPhaseLayer.GetValue()));
        }
    };

    struct PhysicsBody
    {
        JPH::BodyID id;
    };

    JPH::Vec3 toVector(const glm::vec3& vector)
    {
        return {vector.x, vector.y, vector.z};
    }

    JPH::RVec3 toPosition(const glm::vec3& position)
    {
        return {position.x, position.y, position.z};
    }

    JPH::Quat toRotation(const glm::quat& rotation)
    {
        return {rotation.x, rotation.y, rotation.z, rotation.w};
    }

    glm::vec3 fromVector(JPH::Vec3Arg vector)
    {
        return {vector.GetX(), vector.GetY(), vector.GetZ()};
    }

    Transform fromPose(JPH::RVec3Arg position, JPH::QuatArg rotation)
    {
        return {{position.GetX(), position.GetY(), position.GetZ()},
                {rotation.GetW(), rotation.GetX(), rotation.GetY(), rotation.GetZ()}};
    }

    JPH::RefConst<JPH::Shape> compoundShape(std::span<const BoxCollider> boxes)
    {
        if (boxes.empty()) throw std::invalid_argument("Compound shape requires solid boxes");
        JPH::StaticCompoundShapeSettings compound;
        for (const auto& box : boxes)
        {
            if (box.density <= 0 || glm::any(glm::lessThanEqual(box.halfExtents, glm::vec3{0})))
                throw std::invalid_argument("Invalid compound box");
            auto shape = new JPH::BoxShape(toVector(box.halfExtents), std::min(0.01f, glm::min(box.halfExtents.x, glm::min(box.halfExtents.y,box.halfExtents.z))));
            shape->SetDensity(box.density);
            compound.AddShape(toVector(box.center), toRotation(box.rotation), shape);
        }
        const auto result = compound.Create();
        if (result.HasError()) throw std::runtime_error(result.GetError().c_str());
        return result.Get();
    }
}

struct PhysicsWorld::Impl : JPH::ContactListener
{
    explicit Impl(entt::registry& entities) : registry(entities)
    {
        system.Init(4096, 0, 4096, 4096, layers, layers, layers);
        system.SetContactListener(this);
        bodyDestroyed = registry.on_destroy<PhysicsBody>().connect<&Impl::onBodyDestroyed>(*this);
    }

    ~Impl()
    {
        registry.clear<PhysicsBody>();
    }

    JPH::BodyID addBody(const JPH::BodyCreationSettings& settings, JPH::EActivation activation)
    {
        const auto id = system.GetBodyInterface().CreateAndAddBody(settings, activation);
        if (id.IsInvalid())
        {
            throw std::runtime_error("Jolt could not allocate a physics body");
        }
        return id;
    }

    void removeBody(JPH::BodyID id)
    {
        auto& bodies = system.GetBodyInterface();
        bodies.RemoveBody(id);
        bodies.DestroyBody(id);
    }

    void onBodyDestroyed(entt::registry& entities, entt::entity entity)
    {
        const auto id = entities.get<PhysicsBody>(entity).id;
        responses.erase(id.GetIndexAndSequenceNumber());
        if (id == watchedBody)
        {
            watchedBody = {};
            staticImpact.reset();
        }
        removeBody(id);
    }

    void recordDynamicImpact(const JPH::Body& first, const JPH::Body& second,
                             const JPH::ContactManifold& contact)
    {
        const auto count = contact.mRelativeContactPointsOn1.size();
        if (count == 0) return;
        JPH::Vec3 firstOffset = JPH::Vec3::sZero();
        JPH::Vec3 secondOffset = JPH::Vec3::sZero();
        for (JPH::uint i = 0; i < count; ++i)
        {
            firstOffset += contact.mRelativeContactPointsOn1[i];
            secondOffset += contact.mRelativeContactPointsOn2[i];
        }
        const auto firstPoint = contact.mBaseOffset + firstOffset / float(count);
        const auto secondPoint = contact.mBaseOffset + secondOffset / float(count);
        const auto normal = contact.mWorldSpaceNormal;
        const auto localContact = [](const JPH::Body& body, JPH::RVec3Arg point, JPH::SubShapeID subShape) {
            const auto* shape = body.GetShape();
            JPH::SubShapeID remainder;
            const auto child = shape->GetSubShapeTransformedShape(subShape, JPH::Vec3::sZero(),
                JPH::Quat::sIdentity(), JPH::Vec3::sOne(), remainder);
            // A swept contact point can be ahead of the body's current pose.
            const auto local = JPH::Vec3(body.GetInverseCenterOfMassTransform() * point);
            return child.GetWorldSpaceBounds().GetClosestPoint(local);
        };
        const auto firstLocal = localContact(first, firstPoint, contact.mSubShapeID1);
        const auto secondLocal = localContact(second, secondPoint, contact.mSubShapeID2);
        const auto firstArm = first.GetRotation() * firstLocal;
        const auto secondArm = second.GetRotation() * secondLocal;
        const auto firstVelocity = first.GetLinearVelocity() + first.GetAngularVelocity().Cross(firstArm);
        const auto secondVelocity = second.GetLinearVelocity() + second.GetAngularVelocity().Cross(secondArm);
        const float speed = (firstVelocity - secondVelocity).Dot(normal);
        // Discrete collision detection can report separated shapes before they would hit.
        const float separation = JPH::Vec3(secondPoint - firstPoint).Dot(normal);
        if (speed <= 0.0f || separation > speed * physicsStep) return;

        const auto inverseContactMass = [&](const JPH::Body& body, JPH::Vec3Arg arm) {
            const auto axis = arm.Cross(normal);
            return body.GetMotionProperties()->GetInverseMass() +
                   axis.Dot(body.GetInverseInertia().Multiply3x3(axis));
        };
        const float energy = 0.5f * speed * speed /
            (inverseContactMass(first, firstArm) + inverseContactMass(second, secondArm));
        const DynamicImpact impact{
            static_cast<entt::entity>(first.GetUserData() - 1),
            static_cast<entt::entity>(second.GetUserData() - 1),
            fromVector(firstLocal + first.GetShape()->GetCenterOfMass()),
            fromVector(secondLocal + second.GetShape()->GetCenterOfMass()),
            fromVector(JPH::Vec3(secondPoint + (firstPoint - secondPoint) * 0.5f)),
            fromVector(normal), speed, energy};
        // Compound shapes can report several manifolds for the same encounter.
        const auto previous = std::ranges::find_if(dynamicImpacts, [&](const DynamicImpact& other) {
            return impact.first == other.first && impact.second == other.second;
        });
        if (previous == dynamicImpacts.end()) dynamicImpacts.push_back(impact);
        else if (energy > previous->energy) *previous = impact;
    }

    // Physics uses JobSystemSingleThreaded. Record contacts here and handle them after Update returns.
    void OnContactAdded(const JPH::Body& first, const JPH::Body& second,
                        const JPH::ContactManifold& contact, JPH::ContactSettings& settings) override
    {
        if (first.GetUserData() && second.GetUserData() && !settings.mIsSensor)
            recordDynamicImpact(first, second, contact);
        if (!responses.empty() && (first.IsStatic() || second.IsStatic()))
        {
            const auto& moving = first.IsStatic() ? second : first;
            if (const auto entry = responses.find(moving.GetID().GetIndexAndSequenceNumber()); entry != responses.end())
            {
                // Also reached from the CCD path, which honours a sensor set here.
                const auto& response = entry->second;
                settings.mCombinedFriction = response.friction;
                settings.mCombinedRestitution = response.restitution;
                settings.mIsSensor = response.sensor;
                if (!settings.mIsSensor && response.rigidClosingSpeedLimit < std::numeric_limits<float>::infinity())
                {
                    // The manifold normal pushes body 2 out of body 1.
                    const auto outward = first.IsStatic() ? contact.mWorldSpaceNormal : -contact.mWorldSpaceNormal;
                    for (JPH::uint i = 0; i < contact.mRelativeContactPointsOn1.size() && !settings.mIsSensor; ++i)
                    {
                        const auto point = first.IsStatic() ? contact.GetWorldSpaceContactPointOn2(i) :
                                                              contact.GetWorldSpaceContactPointOn1(i);
                        settings.mIsSensor = -moving.GetPointVelocity(point).Dot(outward) > response.rigidClosingSpeedLimit;
                    }
                }
            }
        }
        const bool watchedFirst = first.GetID() == watchedBody && second.IsStatic();
        if (!watchedFirst && !(second.GetID() == watchedBody && first.IsStatic()))
        {
            return;
        }
        const auto& body = watchedFirst ? first : second;
        const auto normal = watchedFirst ? -contact.mWorldSpaceNormal : contact.mWorldSpaceNormal;
        for (JPH::uint i = 0; i < contact.mRelativeContactPointsOn1.size(); ++i)
        {
            const auto staticPoint = watchedFirst ? contact.GetWorldSpaceContactPointOn2(i) :
                                                   contact.GetWorldSpaceContactPointOn1(i);
            const auto bodyPoint = watchedFirst ? contact.GetWorldSpaceContactPointOn1(i) :
                                                   contact.GetWorldSpaceContactPointOn2(i);
            const auto velocity = body.GetPointVelocity(bodyPoint);
            const float speed = -velocity.Dot(normal);
            if (speed > 0.0f && (!staticImpact || speed > staticImpact->closingSpeed))
            {
                staticImpact = StaticImpact{{staticPoint.GetX(), staticPoint.GetY(), staticPoint.GetZ()},
                                            fromVector(normal), speed, fromVector(velocity)};
            }
        }
    }

    void OnContactPersisted(const JPH::Body& first, const JPH::Body& second,
                            const JPH::ContactManifold& contact, JPH::ContactSettings& settings) override
    {
        OnContactAdded(first, second, contact, settings);
    }

    void attachShape(entt::entity entity, const JPH::Shape& shape, float mass, const BodyProperties& properties)
    {
        if (registry.all_of<PhysicsBody>(entity))
        {
            throw std::logic_error("Entity already has a physics body");
        }
        const auto& pose = registry.get<Transform>(entity);
        JPH::BodyCreationSettings body(&shape, toPosition(pose.position), toRotation(pose.rotation),
                                       JPH::EMotionType::Dynamic, moving);
        body.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        body.mMassPropertiesOverride.mMass = mass;
        body.mMotionQuality = JPH::EMotionQuality::LinearCast;
        body.mEnhancedInternalEdgeRemoval = true;
        body.mFriction = properties.friction;
        body.mRestitution = properties.restitution;
        body.mLinearDamping = properties.damping;
        body.mAngularDamping = properties.damping;
        if (properties.reportDynamicImpacts)
            body.mUserData = static_cast<JPH::uint64>(entt::to_integral(entity)) + 1;
        const auto id = addBody(body, JPH::EActivation::Activate);
        try
        {
            registry.emplace<PhysicsBody>(entity, id);
        }
        catch (...)
        {
            removeBody(id);
            throw;
        }
    }

    bool syncTransforms()
    {
        bool changed = false;
        auto view = registry.view<const PhysicsBody, Transform>();
        const auto& bodies = system.GetBodyInterface();
        for (const auto entity : view)
        {
            JPH::RVec3 position;
            JPH::Quat rotation;
            bodies.GetPositionAndRotation(view.get<const PhysicsBody>(entity).id, position, rotation);
            auto& transform = view.get<Transform>(entity);
            Transform next = fromPose(position, rotation);
            next.scale = transform.scale;
            changed |= transform.position != next.position || transform.rotation != next.rotation;
            transform = next;
        }
        return changed;
    }

    entt::registry& registry;
    CollisionLayers layers;
    JPH::TempAllocatorImpl allocator{8 * 1024 * 1024};
    JPH::JobSystemSingleThreaded jobs{JPH::cMaxPhysicsJobs};
    JPH::PhysicsSystem system;
    JPH::BodyID watchedBody;
    std::optional<StaticImpact> staticImpact;
    std::vector<DynamicImpact> dynamicImpacts;
    std::unordered_map<JPH::uint32, StaticContactResponse> responses;
    entt::scoped_connection bodyDestroyed;
    float accumulatedTime = 0.0f;
};

PhysicsWorld::PhysicsWorld(entt::registry& registry)
{
    static const JoltRuntime runtime;
    impl_ = std::make_unique<Impl>(registry);
}

PhysicsWorld::~PhysicsWorld() = default;

void PhysicsWorld::attachBox(entt::entity entity, const glm::vec3& halfExtents, float mass,
                             const BodyProperties& properties)
{
    const JPH::RefConst<JPH::Shape> shape = new JPH::BoxShape(toVector(halfExtents));
    impl_->attachShape(entity, *shape.GetPtr(), mass, properties);
}

void PhysicsWorld::attachCompound(entt::entity entity, std::span<const BoxCollider> boxes, float mass,
                                  const BodyProperties& properties)
{
    const auto shape = compoundShape(boxes);
    impl_->attachShape(entity, *shape.GetPtr(), mass, properties);
}

void PhysicsWorld::replaceCompound(entt::entity entity, std::span<const BoxCollider> boxes, float mass)
{
    if (!(mass > 0)) throw std::invalid_argument("Body mass must be positive");
    const auto shape = compoundShape(boxes);
    const auto previous = bodyState(entity);
    const auto id = impl_->registry.get<PhysicsBody>(entity).id;
    auto& bodies = impl_->system.GetBodyInterface();
    bodies.SetShape(id, shape.GetPtr(), true, JPH::EActivation::Activate);
    {
        JPH::BodyLockWrite lock(impl_->system.GetBodyLockInterface(), id);
        auto properties = shape->GetMassProperties();
        properties.ScaleToMass(mass);
        auto* motion = lock.GetBody().GetMotionProperties();
        motion->SetMassProperties(motion->GetAllowedDOFs(), properties);
    }
    const auto shift = previous.transform.rotation * (fromVector(shape->GetCenterOfMass()) - previous.centerOfMass);
    resetBody(entity, previous.transform, previous.linearVelocity + glm::cross(previous.angularVelocity, shift), previous.angularVelocity);
}

void PhysicsWorld::setBodyMass(entt::entity entity, float mass)
{
    if (!(mass > 0.0f) || !std::isfinite(mass)) throw std::invalid_argument("Body mass must be finite and positive");
    const auto id = impl_->registry.get<PhysicsBody>(entity).id;
    JPH::BodyLockWrite lock(impl_->system.GetBodyLockInterface(), id);
    lock.GetBody().GetMotionProperties()->ScaleToMass(mass);
}

void PhysicsWorld::detachBody(entt::entity entity)
{
    impl_->registry.remove<PhysicsBody>(entity);
}

void PhysicsWorld::attachStaticMesh(entt::entity entity, std::span<const glm::vec3> vertices,
                                    std::span<const unsigned int> indices, const BodyProperties& properties)
{
    if (impl_->registry.all_of<PhysicsBody>(entity))
    {
        throw std::logic_error("Entity already has a physics body");
    }
    if (indices.empty() || indices.size() % 3 != 0 ||
        std::ranges::any_of(indices, [&](unsigned int index) { return index >= vertices.size(); }))
    {
        throw std::invalid_argument("Static mesh requires valid indexed triangles");
    }
    JPH::TriangleList triangles;
    triangles.reserve(indices.size() / 3);
    for (std::size_t i = 0; i < indices.size(); i += 3)
    {
        triangles.emplace_back(toVector(vertices[indices[i]]), toVector(vertices[indices[i + 1]]),
                               toVector(vertices[indices[i + 2]]));
    }
    JPH::MeshShapeSettings mesh(triangles);
    mesh.mBuildQuality = JPH::MeshShapeSettings::EBuildQuality::FavorBuildSpeed;
    const auto shape = mesh.Create();
    if (shape.HasError())
    {
        throw std::runtime_error(shape.GetError().c_str());
    }
    const auto& pose = impl_->registry.get<Transform>(entity);
    JPH::BodyCreationSettings body(shape.Get().GetPtr(), toPosition(pose.position), toRotation(pose.rotation),
                                   JPH::EMotionType::Static, stationary);
    body.mFriction = properties.friction;
    body.mRestitution = properties.restitution;
    const auto id = impl_->addBody(body, JPH::EActivation::DontActivate);
    try
    {
        impl_->registry.emplace<PhysicsBody>(entity, id);
    }
    catch (...)
    {
        impl_->removeBody(id);
        throw;
    }
}

void PhysicsWorld::watchStaticImpacts(entt::entity entity)
{
    impl_->watchedBody = impl_->registry.get<PhysicsBody>(entity).id;
    impl_->staticImpact.reset();
}

std::optional<StaticImpact> PhysicsWorld::takeStaticImpact()
{
    return std::exchange(impl_->staticImpact, std::nullopt);
}

std::span<const DynamicImpact> PhysicsWorld::dynamicImpacts() const
{
    return impl_->dynamicImpacts;
}

void PhysicsWorld::setStaticContactResponse(entt::entity entity, const StaticContactResponse& response)
{
    impl_->responses[impl_->registry.get<PhysicsBody>(entity).id.GetIndexAndSequenceNumber()] = response;
}

void PhysicsWorld::clearStaticContactResponse(entt::entity entity)
{
    if (const auto* body = impl_->registry.try_get<PhysicsBody>(entity))
    {
        impl_->responses.erase(body->id.GetIndexAndSequenceNumber());
    }
}

MassProperties PhysicsWorld::massProperties(entt::entity entity) const
{
    const auto id = impl_->registry.get<PhysicsBody>(entity).id;
    JPH::BodyLockRead lock(impl_->system.GetBodyLockInterface(), id);
    const auto& body = lock.GetBody();
    const auto* motion = body.GetMotionProperties();
    const auto inertia = motion->GetInverseInertiaForRotation(JPH::Mat44::sRotation(body.GetRotation()));
    MassProperties result;
    result.inverseMass = motion->GetInverseMass();
    for (int column = 0; column < 3; ++column)
    {
        const auto axis = inertia.GetColumn3(column);
        result.inverseInertia[column] = {axis.GetX(), axis.GetY(), axis.GetZ()};
    }
    return result;
}

void PhysicsWorld::setVelocity(entt::entity entity, const glm::vec3& linearVelocity, const glm::vec3& angularVelocity)
{
    const auto id = impl_->registry.get<PhysicsBody>(entity).id;
    impl_->system.GetBodyInterface().SetLinearAndAngularVelocity(id, toVector(linearVelocity), toVector(angularVelocity));
}

std::vector<glm::vec3> PhysicsWorld::dynamicBodyPositions() const
{
    std::vector<glm::vec3> positions;
    const auto& bodies = impl_->system.GetBodyInterface();
    const auto view = impl_->registry.view<const PhysicsBody, const Transform>();
    for (const auto entity : view)
    {
        if (bodies.GetMotionType(view.get<const PhysicsBody>(entity).id) == JPH::EMotionType::Dynamic)
        {
            positions.push_back(view.get<const Transform>(entity).position);
        }
    }
    return positions;
}

void PhysicsWorld::activateBodies(const glm::vec3& minimum, const glm::vec3& maximum)
{
    impl_->system.GetBodyInterface().ActivateBodiesInAABox(
        JPH::AABox(toVector(minimum), toVector(maximum)), {}, {});
}

void PhysicsWorld::resetBody(entt::entity entity, const Transform& transform, const glm::vec3& linearVelocity,
                             const glm::vec3& angularVelocity)
{
    const auto id = impl_->registry.get<PhysicsBody>(entity).id;
    auto& bodies = impl_->system.GetBodyInterface();
    bodies.SetPositionRotationAndVelocity(id, toPosition(transform.position),
        toRotation(transform.rotation), toVector(linearVelocity), toVector(angularVelocity));
    bodies.ActivateBody(id);
    impl_->registry.get<Transform>(entity) = transform;
}

BodyState PhysicsWorld::bodyState(entt::entity entity) const
{
    const auto id = impl_->registry.get<PhysicsBody>(entity).id;
    const auto& bodies = impl_->system.GetBodyInterface();
    JPH::RVec3 position;
    JPH::Quat rotation;
    JPH::Vec3 linear;
    JPH::Vec3 angular;
    bodies.GetPositionAndRotation(id, position, rotation);
    bodies.GetLinearAndAngularVelocity(id, linear, angular);
    auto pose = fromPose(position, rotation);
    pose.scale = impl_->registry.get<Transform>(entity).scale;
    return {pose, fromVector(linear), fromVector(angular), fromVector(bodies.GetShape(id)->GetCenterOfMass())};
}

void PhysicsWorld::applyForceAndTorque(entt::entity entity, const glm::vec3& force, const glm::vec3& torque)
{
    const auto id = impl_->registry.get<PhysicsBody>(entity).id;
    impl_->system.GetBodyInterface().AddForceAndTorque(id, toVector(force), toVector(torque));
}

bool PhysicsWorld::update(float deltaSeconds, const std::function<void(float)>& beforeStep,
                          const std::function<void()>& afterStep)
{
    FrameTrace::Scope timing(FrameTrace::Physics);
    // Drop excess wall time after a stall instead of spending subsequent frames
    // trying to catch up with more expensive collision/destruction work.
    impl_->accumulatedTime = std::min(impl_->accumulatedTime + std::max(0.0f, deltaSeconds),
                                     physicsStep * maxStepsPerUpdate);
    const int steps = std::min(maxStepsPerUpdate, static_cast<int>((impl_->accumulatedTime + physicsStep * 0.00001f) / physicsStep));
    if (steps == 0)
    {
        return false;
    }

    impl_->accumulatedTime = std::max(0.0f, impl_->accumulatedTime - steps * physicsStep);
    for (int step = 0; step < steps; ++step)
    {
        if (beforeStep)
        {
            beforeStep(physicsStep);
        }
        impl_->dynamicImpacts.clear();
        {
            FrameTrace::Scope solverTiming(FrameTrace::PhysicsSolver);
            const auto errors = impl_->system.Update(physicsStep, 1, &impl_->allocator, &impl_->jobs);
            if (errors != JPH::EPhysicsUpdateError::None)
            {
                throw std::runtime_error("Jolt exceeded the physics update capacity");
            }
        }
        if (afterStep)
        {
            afterStep();
        }
    }
    return impl_->syncTransforms();
}
