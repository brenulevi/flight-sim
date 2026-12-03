#pragma once

#include <functional>
#include <memory>
#include <span>
#include <vector>
#include "ballistics.h"
#include "particles/particle_system.h"

void emitProjectileImpact(ParticleSystem& particles, glm::vec3 point, glm::vec3 normal, bool metal);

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

// Ballistic simulation and gun cadence run on the same fixed clock as vehicle physics.
// Sweeps and damage are supplied by the world, keeping this simulation headless.
class ProjectileWeapon
{
public:
    static constexpr float reloadSeconds = 2.0f;
    using Trace = std::function<std::optional<ProjectileHit>(glm::vec3,glm::vec3,entt::entity)>;
    using Impact = std::function<void(const ProjectileHit&,glm::vec3,const WeaponDefinition&)>;
    explicit ProjectileWeapon(WeaponDefinition weapon, bool renderEffects = true);
    void setReplicaState(int ammunition, float hitFeedback, float reloadRemaining);
    void emitMuzzle(const BodyState& shooter);
    void emitTracer(glm::vec3 start, glm::vec3 end, int samples = 5);
    void stepEffects(float seconds);
    void setTrigger(bool down) { trigger_ = down; }
    void requestReload();
    // Rounds aboard: the gun's feed plus the reserve, or nothing when the reserve is unlimited.
    std::optional<int> roundsAboard() const { return reserveRounds_ ? std::optional{ammunition_ + *reserveRounds_} : std::nullopt; }
    // Rounds lost with their ammunition box leave the reserve first, then the gun.
    void discardRounds(int rounds);
    void reset();
    void step(float seconds, const BodyState& shooter, entt::entity owner, bool enabled,
              const Trace& trace, const Impact& impact);
    const WeaponDefinition& definition() const { return weapon_; }
    int ammunition() const { return ammunition_; }
    std::optional<int> reserveRounds() const { return reserveRounds_; }
    float reloadRemaining() const { return reloadRemaining_; }
    std::optional<float> reloadProgress() const
    {
        if (reloadRemaining_ <= 0) return std::nullopt;
        return 1.0f - reloadRemaining_ / reloadSeconds;
    }
    std::span<const GunProjectile> projectiles() const { return projectiles_; }
    std::shared_ptr<ParticleSystem> particles() const { return particles_; }
    float hitFeedback() const { return hitFeedback_; }

private:
    WeaponDefinition weapon_;
    int ammunition_ = 0, fired_ = 0;
    std::optional<int> reserveRounds_;
    float cooldown_ = 0, hitFeedback_ = 0;
    float reloadRemaining_ = 0;
    bool trigger_ = false;
    std::vector<GunProjectile> projectiles_;
    std::shared_ptr<ParticleSystem> particles_;
};
