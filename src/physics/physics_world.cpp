#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include "physics_world.h"

#include <algorithm>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

#include <entt/entity/registry.hpp>

#include "world/terrain.h"

namespace
{
    constexpr float physicsStep = 1.0f / 120.0f;
    constexpr float terrainMargin = Terrain::chunkSize / 4.0f;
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
        for (const auto& entry : terrainBodies)
        {
            removeBody(entry.second);
        }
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
        if (id == watchedBody)
        {
            watchedBody = {};
            terrainImpact.reset();
        }
        removeBody(id);
    }

    // Physics uses JobSystemSingleThreaded. Record contacts here and handle them after Update returns.
    void OnContactAdded(const JPH::Body& first, const JPH::Body& second,
                        const JPH::ContactManifold& contact, JPH::ContactSettings&) override
    {
        const bool aircraftFirst = first.GetID() == watchedBody && second.IsStatic();
        if (!aircraftFirst && !(second.GetID() == watchedBody && first.IsStatic()))
        {
            return;
        }
        const auto& body = aircraftFirst ? first : second;
        const auto normal = aircraftFirst ? -contact.mWorldSpaceNormal : contact.mWorldSpaceNormal;
        for (JPH::uint i = 0; i < contact.mRelativeContactPointsOn1.size(); ++i)
        {
            const auto groundPoint = aircraftFirst ? contact.GetWorldSpaceContactPointOn2(i) :
                                                     contact.GetWorldSpaceContactPointOn1(i);
            const auto bodyPoint = aircraftFirst ? contact.GetWorldSpaceContactPointOn1(i) :
                                                   contact.GetWorldSpaceContactPointOn2(i);
            const auto velocity = body.GetPointVelocity(bodyPoint);
            const float speed = -velocity.Dot(normal);
            if (speed > 0.0f && (!terrainImpact || speed > terrainImpact->closingSpeed))
            {
                terrainImpact = TerrainImpact{{groundPoint.GetX(), groundPoint.GetY(), groundPoint.GetZ()},
                                               fromVector(normal), speed, fromVector(velocity)};
            }
        }
    }

    void attachShape(entt::entity entity, const JPH::Shape& shape, float mass, float restitution, float damping)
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
        body.mFriction = 0.65f;
        body.mRestitution = restitution;
        body.mLinearDamping = damping;
        body.mAngularDamping = damping;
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

    JPH::BodyID addTerrainChunk(const TerrainChunk& chunk)
    {
        const glm::vec3 origin{chunk.minimum.x, 0, chunk.minimum.z};
        const auto local = [&](unsigned int index) { return toVector(chunk.vertices[index].position - origin); };
        JPH::TriangleList triangles;
        triangles.reserve(chunk.indices.size() / 3);
        for (std::size_t i = 0; i < chunk.indices.size(); i += 3)
        {
            triangles.emplace_back(local(chunk.indices[i]), local(chunk.indices[i + 1]), local(chunk.indices[i + 2]));
        }

        JPH::MeshShapeSettings mesh(triangles);
        mesh.mBuildQuality = JPH::MeshShapeSettings::EBuildQuality::FavorBuildSpeed;
        const auto shape = mesh.Create();
        if (shape.HasError())
        {
            throw std::runtime_error(shape.GetError().c_str());
        }
        JPH::BodyCreationSettings body(shape.Get().GetPtr(), toPosition(origin), JPH::Quat::sIdentity(),
                                       JPH::EMotionType::Static, stationary);
        body.mFriction = 0.8f;
        body.mRestitution = 0.35f;
        return addBody(body, JPH::EActivation::DontActivate);
    }

    void updateTerrainColliders(const Terrain& terrain)
    {
        neededChunks.clear();
        for (const auto entity : registry.view<const PhysicsBody, const Transform>())
        {
            const auto& position = registry.get<const Transform>(entity).position;
            const auto first = Terrain::chunkAt(position.x - terrainMargin, position.z - terrainMargin);
            const auto last = Terrain::chunkAt(position.x + terrainMargin, position.z + terrainMargin);
            for (int z = first.z; z <= last.z; ++z)
            {
                for (int x = first.x; x <= last.x; ++x)
                {
                    neededChunks.push_back({x, z});
                }
            }
        }
        std::ranges::sort(neededChunks);
        const auto unique = std::ranges::unique(neededChunks);
        neededChunks.erase(unique.begin(), unique.end());

        std::erase_if(terrainBodies, [this](const auto& entry) {
            if (std::ranges::binary_search(neededChunks, entry.first))
            {
                return false;
            }
            removeBody(entry.second);
            return true;
        });
        for (const auto coord : neededChunks)
        {
            if (!terrainBodies.contains(coord))
            {
                const auto entry = terrainBodies.try_emplace(coord).first;
                try
                {
                    entry->second = addTerrainChunk(terrain.buildChunk(coord));
                }
                catch (...)
                {
                    terrainBodies.erase(entry);
                    throw;
                }
            }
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
            const Transform next = fromPose(position, rotation);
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
    std::optional<TerrainImpact> terrainImpact;
    entt::scoped_connection bodyDestroyed;
    std::map<ChunkCoord, JPH::BodyID> terrainBodies;
    std::vector<ChunkCoord> neededChunks;
    float accumulatedTime = 0.0f;
};

PhysicsWorld::PhysicsWorld(entt::registry& registry)
{
    static const JoltRuntime runtime;
    impl_ = std::make_unique<Impl>(registry);
}

PhysicsWorld::~PhysicsWorld() = default;

void PhysicsWorld::attachBox(entt::entity entity, const glm::vec3& halfExtents, float mass)
{
    const JPH::RefConst<JPH::Shape> shape = new JPH::BoxShape(toVector(halfExtents));
    impl_->attachShape(entity, *shape.GetPtr(), mass, 0.35f, 0.05f);
}

void PhysicsWorld::attachCompound(entt::entity entity, std::span<const BoxCollider> boxes, float mass)
{
    JPH::StaticCompoundShapeSettings compound;
    for (const auto& box : boxes)
    {
        compound.AddShape(toVector(box.center), JPH::Quat::sIdentity(), new JPH::BoxShape(toVector(box.halfExtents)));
    }
    const auto shape = compound.Create();
    if (shape.HasError())
    {
        throw std::runtime_error(shape.GetError().c_str());
    }
    // Aircraft damping and drag come from the flight model.
    impl_->attachShape(entity, *shape.Get().GetPtr(), mass, 0.0f, 0.0f);
}

void PhysicsWorld::detachBody(entt::entity entity)
{
    impl_->registry.remove<PhysicsBody>(entity);
}

void PhysicsWorld::watchTerrainImpacts(entt::entity entity)
{
    impl_->watchedBody = impl_->registry.get<PhysicsBody>(entity).id;
    impl_->terrainImpact.reset();
}

std::optional<TerrainImpact> PhysicsWorld::takeTerrainImpact()
{
    return std::exchange(impl_->terrainImpact, std::nullopt);
}

void PhysicsWorld::refreshTerrain(const Terrain& terrain, std::span<const ChunkCoord> affected)
{
    for (const auto coord : affected)
    {
        if (auto entry = impl_->terrainBodies.find(coord); entry != impl_->terrainBodies.end())
        {
            const auto chunk = terrain.buildChunk(coord);
            const auto replacement = impl_->addTerrainChunk(chunk);
            impl_->removeBody(std::exchange(entry->second, replacement));
            auto& bodies = impl_->system.GetBodyInterface();
            const JPH::Vec3 padding = JPH::Vec3::sReplicate(8.0f);
            bodies.ActivateBodiesInAABox(JPH::AABox(toVector(chunk.minimum) - padding,
                                                  toVector(chunk.maximum) + padding),
                                        {}, {});
        }
    }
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
    return {fromPose(position, rotation), fromVector(linear), fromVector(angular)};
}

void PhysicsWorld::applyForceAndTorque(entt::entity entity, const glm::vec3& force, const glm::vec3& torque)
{
    const auto id = impl_->registry.get<PhysicsBody>(entity).id;
    impl_->system.GetBodyInterface().AddForceAndTorque(id, toVector(force), toVector(torque));
}

bool PhysicsWorld::update(float deltaSeconds, const Terrain& terrain, const std::function<void(float)>& beforeStep,
                          const std::function<void()>& afterStep)
{
    impl_->accumulatedTime += deltaSeconds;
    if (impl_->accumulatedTime < physicsStep)
    {
        return false;
    }

    impl_->updateTerrainColliders(terrain);
    while (impl_->accumulatedTime >= physicsStep)
    {
        if (beforeStep)
        {
            beforeStep(physicsStep);
        }
        const auto errors = impl_->system.Update(physicsStep, 1, &impl_->allocator, &impl_->jobs);
        if (errors != JPH::EPhysicsUpdateError::None)
        {
            throw std::runtime_error("Jolt exceeded the physics update capacity");
        }
        impl_->accumulatedTime -= physicsStep;
        if (afterStep)
        {
            afterStep();
        }
    }
    return impl_->syncTransforms();
}
