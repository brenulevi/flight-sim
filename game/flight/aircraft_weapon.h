#pragma once

#include <array>
#include "aircraft_layout.h"
#include "weapons/ballistics.h"

inline constexpr WeaponDefinition aircraftWeapon{
    .name = "7.7 MM",
    .muzzleSpeed = 1260,
    .projectileMass = 0.500f,
    .roundsPerSecond = 35,
    .lifetime = 4,
    .vehicleCutRadius = 0.18f,
    .terrainCutRadius = 0.46f,
    .ammunition = 1200,
    .muzzleOffset = {0, -0.12f, -4.3f}
};

struct AircraftAmmoPreset
{
    std::string_view label;
    WeaponDefinition weapon;
    int capacityPercent;
};

inline constexpr std::array<AircraftAmmoPreset, static_cast<std::size_t>(AircraftAmmo::count)> aircraftAmmoPresets{{
    {"STANDARD", aircraftWeapon, 100},
    {"LIGHT", [] {
        auto weapon = aircraftWeapon;
        weapon.name = "LIGHT AMMO";
        weapon.muzzleSpeed *= 1.1f;
        weapon.projectileMass *= 0.5f;
        weapon.vehicleCutRadius *= 0.75f;
        weapon.terrainCutRadius *= 0.75f;
        return weapon;
    }(), 160},
    {"HEAVY", [] {
        auto weapon = aircraftWeapon;
        weapon.name = "HEAVY AMMO";
        weapon.muzzleSpeed *= 0.85f;
        weapon.projectileMass *= 1.8f;
        weapon.vehicleCutRadius *= 1.2f;
        weapon.terrainCutRadius *= 1.2f;
        return weapon;
    }(), 55},
}};
