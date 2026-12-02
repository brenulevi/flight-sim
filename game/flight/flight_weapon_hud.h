#pragma once

#include "weapons/projectile_weapon.h"
#include "rendering/render_view.h"

class Terrain;
class UiCanvas;

class FlightWeaponHud
{
public:
    void build(UiCanvas& canvas, const RenderView& view, const ProjectileWeapon& weapons,
               const BodyState& shooter, const Terrain& terrain, const std::optional<BodyState>& target) const;
};
