#pragma once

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
