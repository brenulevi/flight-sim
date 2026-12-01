#pragma once

#include <functional>
#include <memory>
#include <span>
#include <vector>
#include "ballistics.h"
#include "particles/particle_system.h"

struct GunProjectile
{
    glm::vec3 position, velocity;
    entt::entity owner = entt::null;
    float age = 0;
    bool tracer = false;
};

struct ProjectileHit
{
    float fraction;
    glm::vec3 point, normal;
    entt::entity entity = entt::null; // null means terrain
};

// Ballistic simulation and gun cadence run on the same fixed clock as the aircraft.
// Sweeps and damage are supplied by the world, keeping this simulation headless.
class FlightWeapons
{
public:
    using Trace = std::function<std::optional<ProjectileHit>(glm::vec3,glm::vec3,entt::entity)>;
    using Impact = std::function<void(const ProjectileHit&,glm::vec3,const WeaponDefinition&)>;
    explicit FlightWeapons(WeaponDefinition weapon = {}, bool renderEffects = true);
    void setReplicaState(int ammunition, float hitFeedback);
    void emitMuzzle(const BodyState& shooter);
    void emitImpact(glm::vec3 point, glm::vec3 normal, bool metal);
    void emitTracer(glm::vec3 start, glm::vec3 end, int samples = 5);
    void stepEffects(float seconds);
    void setTrigger(bool down) { trigger_ = down; }
    void reset();
    void step(float seconds, const BodyState& shooter, entt::entity owner, bool enabled,
              const Trace& trace, const Impact& impact);
    const WeaponDefinition& definition() const { return weapon_; }
    int ammunition() const { return ammunition_; }
    std::span<const GunProjectile> projectiles() const { return projectiles_; }
    std::shared_ptr<ParticleSystem> particles() const { return particles_; }
    float hitFeedback() const { return hitFeedback_; }

private:
    WeaponDefinition weapon_;
    int ammunition_ = 0, fired_ = 0;
    float cooldown_ = 0, hitFeedback_ = 0;
    bool trigger_ = false;
    std::vector<GunProjectile> projectiles_;
    std::shared_ptr<ParticleSystem> particles_;
};
