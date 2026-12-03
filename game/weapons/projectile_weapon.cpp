#include "projectile_weapon.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <glm/geometric.hpp>

ProjectileWeapon::ProjectileWeapon(WeaponDefinition weapon, bool renderEffects)
    : weapon_(weapon), particles_(renderEffects ? std::make_shared<ParticleSystem>(4096) : nullptr)
{
    if (weapon.roundsPerSecond <= 0 || weapon.muzzleSpeed <= 0 || weapon.lifetime <= 0 || weapon.projectileMass <= 0 ||
        weapon.ammunition < 0 || weapon.carriedRounds.value_or(0) < 0)
        throw std::invalid_argument("Invalid weapon ballistics");
    reset();
}

void ProjectileWeapon::reset()
{
    ammunition_ = weapon_.ammunition;
    reserveRounds_.reset();
    if (weapon_.carriedRounds)
    {
        ammunition_ = std::min(ammunition_, *weapon_.carriedRounds);
        reserveRounds_ = *weapon_.carriedRounds - ammunition_;
    }
    cooldown_ = hitFeedback_ = reloadRemaining_ = 0;
    fired_ = 0; trigger_ = false;
    projectiles_.clear();
    if (particles_) particles_->clear();
}

void emitProjectileImpact(ParticleSystem& particles, glm::vec3 point, glm::vec3 normal, bool metal)
{
    const auto reference = std::abs(normal.y) > 0.9f ? glm::vec3{1,0,0} : glm::vec3{0,1,0};
    const auto side = glm::normalize(glm::cross(normal,reference));
    const auto across = glm::cross(normal,side);
    for (int i = 0; i < 10; ++i)
    {
        const float angle = i * 2.39996f;
        ParticleSpawn p;
        p.position = point + normal * 0.08f;
        p.velocity = normal * (2.0f+i*0.4f) + (side*std::cos(angle)+across*std::sin(angle))*2.6f;
        p.color = metal ? glm::vec4{1,0.72f,0.2f,1} : glm::vec4{0.5f,0.35f,0.19f,0.8f};
        p.radius = metal ? 0.04f : 0.10f; p.endRadius = metal ? 0.01f : 0.35f;
        p.lifetime = metal ? 0.22f : 0.6f;
        p.shape = metal ? ParticleShape::Disc : ParticleShape::Cloud;
        particles.emit(p);
    }
}

void ProjectileWeapon::requestReload()
{
    if (ammunition_ < weapon_.ammunition && reserveRounds_.value_or(1) > 0 && reloadRemaining_ <= 0)
        reloadRemaining_ = reloadSeconds;
}

void ProjectileWeapon::discardRounds(int rounds)
{
    if (rounds <= 0) return;
    if (reserveRounds_)
    {
        const int fromReserve = std::min(rounds, *reserveRounds_);
        *reserveRounds_ -= fromReserve;
        rounds -= fromReserve;
    }
    ammunition_ = std::max(0, ammunition_ - rounds);
}

void ProjectileWeapon::setReplicaState(int ammunition, float hitFeedback, float reloadRemaining)
{
    ammunition_ = ammunition;
    hitFeedback_ = hitFeedback;
    reloadRemaining_ = reloadRemaining;
}

void ProjectileWeapon::emitMuzzle(const BodyState& shooter)
{
    if (!particles_) return;
    ParticleSpawn flash;
    flash.position = Ballistics::muzzlePosition(shooter, weapon_);
    flash.velocity = Ballistics::muzzleVelocity(shooter, weapon_);
    flash.acceleration = glm::vec3{0}; flash.color = {1,0.8f,0.3f,0.9f};
    flash.radius = 0.20f; flash.endRadius = 0.03f; flash.lifetime = 0.025f;
    particles_->emit(flash);
}

void ProjectileWeapon::emitTracer(glm::vec3 start, glm::vec3 end, int samples)
{
    if (!particles_) return;
    for (int i = 0; i < samples; ++i)
    {
        ParticleSpawn streak;
        streak.position = glm::mix(start, end, static_cast<float>(i) / (samples - 1));
        streak.acceleration = glm::vec3{0};
        streak.color = {1,0.65f,0.16f,0.95f};
        streak.radius = 0.075f;
        streak.endRadius = 0.025f;
        streak.lifetime = 0.045f;
        particles_->emit(streak);
    }
}

void ProjectileWeapon::stepEffects(float seconds)
{
    if (particles_) particles_->update(seconds);
    hitFeedback_ = std::max(0.0f, hitFeedback_ - seconds);
}

void ProjectileWeapon::step(float seconds, const BodyState& shooter, entt::entity owner, bool enabled,
                         const Trace& trace, const Impact& impact)
{
    if (seconds <= 0) return;
    stepEffects(seconds);
    const bool reloading = reloadRemaining_ > 0;
    if (reloading)
    {
        reloadRemaining_ = enabled ? std::max(0.0f, reloadRemaining_ - seconds) : 0.0f;
        if (enabled && reloadRemaining_ <= 1e-5f)
        {
            reloadRemaining_ = 0;
            const int missing = weapon_.ammunition - ammunition_;
            const int transfer = std::min(missing, reserveRounds_.value_or(missing));
            ammunition_ += transfer;
            if (reserveRounds_) *reserveRounds_ -= transfer;
        }
    }
    // Retain cadence when releasing/repressing the trigger; no click-rate exploit.
    if (trigger_ && enabled && !reloading && ammunition_ > 0 && cooldown_ <= 1e-6f && projectiles_.size() < 128)
    {
        const auto velocity = Ballistics::launchVelocity(shooter, weapon_);
        projectiles_.push_back({Ballistics::muzzlePosition(shooter, weapon_),velocity,owner,0,(fired_++ % 3)==0});
        --ammunition_;
        cooldown_ += 1.0f/weapon_.roundsPerSecond;
        emitMuzzle(shooter);
    }
    cooldown_ = std::max(0.0f,cooldown_-seconds);
    std::erase_if(projectiles_,[&](GunProjectile& p) {
        const float elapsed = std::min(seconds,weapon_.lifetime-p.age);
        const auto end = Ballistics::position(p.position,p.velocity,elapsed);
        const auto hit = trace(p.position,end,p.owner);
        const auto stop = hit ? glm::mix(p.position,end,hit->fraction) : end;
        if (p.tracer) emitTracer(p.position, stop);
        if (hit)
        {
            impact(*hit,p.velocity+Ballistics::gravity*(elapsed*hit->fraction),weapon_);
            if (particles_) emitProjectileImpact(*particles_, hit->point, hit->normal, hit->entity != entt::null);
            if (hit->entity != entt::null) hitFeedback_ = 0.18f;
            return true;
        }
        p.position = end; p.velocity += Ballistics::gravity*elapsed; p.age += elapsed;
        return p.age >= weapon_.lifetime-1e-6f;
    });
}
