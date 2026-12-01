#include "aircraft_crash.h"

#include <algorithm>

#include "aircraft_instance.h"
#include "effects/impact_particles.h"
#include "terrain/terrain_collision.h"
#include "terrain/terrain_streamer.h"

AircraftCrashSystem::AircraftCrashSystem(AircraftInstance& aircraft, Terrain& terrain,
                                         TerrainCollision& collision, TerrainStreamer* chunks, ImpactParticles& particles)
    : aircraft_(aircraft), terrain_(terrain), collision_(collision), chunks_(chunks), particles_(particles)
{
}

std::optional<StaticImpact> AircraftCrashSystem::update(float seconds)
{
    cooldown_=std::max(0.0f,cooldown_-seconds);
    const auto impact=aircraft_.takeImpact();
    if (!impact) return std::nullopt;
    point_=impact->point;
    if (impact->closingSpeed<6.0f || cooldown_>0) return std::nullopt;
    cooldown_=craterInterval;
    const auto affected=terrain_.carveCrater(impact->point,impact->normal,impact->velocity);
    // Terrain colliders rebuild on a worker; the old collider stays until the new one is
    // installed. Damage already uses the edited terrain through Terrain::solidAt.
    collision_.refresh(affected,false);
    if (chunks_)
    {
        chunks_->refresh(affected,false);
        particles_.emit(*impact);
    }
    return impact;
}
