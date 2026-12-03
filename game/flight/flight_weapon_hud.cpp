#include "flight_weapon_hud.h"
#include "flight_world.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <glm/geometric.hpp>
#include "terrain/terrain.h"
#include "ui/ui_canvas.h"

namespace
{
    constexpr glm::vec4 amber{1,0.77f,0.26f,1};
    constexpr glm::vec4 white{0.88f,0.96f,1,1};
    constexpr glm::vec4 shadow{0.018f,0.025f,0.035f,0.9f};

    std::optional<glm::vec2> project(const RenderView& view, glm::vec2 size, glm::vec3 world)
    {
        const auto p = view.viewProjection()*glm::vec4{world,1};
        if (p.w <= 0.001f || std::abs(p.x)>p.w*0.94f || std::abs(p.y)>p.w*0.88f) return std::nullopt;
        return glm::vec2{1+p.x/p.w,1-p.y/p.w}*size*0.5f;
    }

    void line(UiCanvas& canvas, glm::vec2 a, glm::vec2 b, glm::vec4 color)
    {
        canvas.line(a,b,3.4f,shadow); canvas.line(a,b,1.3f,color);
    }

    void text(UiCanvas& canvas, glm::vec2 p, std::string_view value, glm::vec4 color)
    {
        p.x = std::clamp(p.x,8.0f,std::max(8.0f,canvas.size().x-canvas.measureText(value,1.15f).x-8));
        p.y = std::clamp(p.y,8.0f,canvas.size().y-16);
        canvas.text(p+glm::vec2{1,1},value,1.15f,shadow); canvas.text(p,value,1.15f,color);
    }
}

void FlightWeaponHud::build(UiCanvas& canvas, const RenderView& view, const ProjectileWeapon& weapons,
    const BodyState& shooter, const Terrain& terrain, const std::optional<BodyState>& target) const
{
    if (view.width <= 0 || view.height <= 0) return;
    const float scale = std::min({view.width/520.0f,view.height/600.0f,1.75f});
    const glm::vec2 size{view.width/scale,view.height/scale};
    canvas.setSize(size);
    const auto& weapon = weapons.definition();
    const auto origin = Ballistics::muzzlePosition(shooter, weapon);
    const auto inherited = Ballistics::muzzleVelocity(shooter, weapon);
    const auto solution = target ? Ballistics::intercept(origin,inherited,target->transform.position,target->linearVelocity,weapon)
                                 : std::nullopt;
    if (weapons.hitFeedback() > 0)
    {
        const auto velocity = Ballistics::launchVelocity(shooter, weapon);
        const float seconds = solution ? solution->seconds : 600.0f/std::max(glm::length(velocity),1.0f);
        auto shotPoint = Ballistics::position(origin,velocity,seconds);
        // Place hit feedback at the shot projection, clipped to the live terrain.
        const float horizon = solution ? seconds : weapon.lifetime;
        auto start = origin;
        for (float time = 0; time < horizon; time += 1.0f/30)
        {
            const float endTime = std::min(time+1.0f/30,horizon);
            const auto end = Ballistics::position(origin,velocity,endTime);
            if (const auto hit = terrain.trace(start,end))
            {
                shotPoint = glm::mix(start,end,hit->fraction);
                break;
            }
            start = end;
        }
        if (const auto point = project(view,size,shotPoint))
            for (float x : {-1.0f,1.0f}) for (float y : {-1.0f,1.0f})
                line(canvas,*point+glm::vec2{x*8,y*8},*point+glm::vec2{x*13,y*13},amber);
    }
    if (solution)
    {
        // This cue represents the required barrel direction, as does the existing
        // nose cross. Project from the camera to avoid chase-camera parallax.
        const auto aimPoint = view.cameraPosition+solution->direction*1000.0f;
        if (const auto point = project(view,size,aimPoint))
        {
            if (const auto targetPoint = project(view,size,target->transform.position))
                line(canvas,*point,*targetPoint,{amber.r,amber.g,amber.b,0.45f});
            canvas.circle(*point,9,3.4f,shadow); canvas.circle(*point,9,1.4f,amber);
            line(canvas,*point-glm::vec2{13,0},*point-glm::vec2{9,0},amber);
            line(canvas,*point+glm::vec2{9,0},*point+glm::vec2{13,0},amber);
            // Keep cue labels clear of the heading tape and lower instruments.
            if (point->y > 116 && point->y < size.y-140)
                text(canvas,*point+glm::vec2{14,-21},"AIM",amber);
        }
        char flightTime[48];
        std::snprintf(flightTime,sizeof(flightTime),"ROUND FLIGHT TIME %.2f S",solution->seconds);
        text(canvas,{20,size.y-47},flightTime,amber);
    }
    char status[64];
    const auto reserve = weapons.reserveRounds();
    if (reserve)
        std::snprintf(status,sizeof(status),"%.*s  %d / %d   %d RESERVE",static_cast<int>(weapon.name.size()),weapon.name.data(),
                      weapons.ammunition(),weapon.ammunition,*reserve);
    else
        std::snprintf(status,sizeof(status),"%.*s  %03d / %03d",static_cast<int>(weapon.name.size()),weapon.name.data(),
                      weapons.ammunition(),weapon.ammunition);
    text(canvas,{20,size.y-104},status,amber);
    if (!weapons.reloadProgress())
        text(canvas,{20,size.y-85},reserve && *reserve == 0 ? (weapons.ammunition() > 0 ? "LMB: FIRE" : "OUT OF AMMO") :
             (weapons.ammunition() > 0 ? "LMB: FIRE   R: RELOAD" : "EMPTY - R: RELOAD"),white);
    text(canvas,{20,size.y-66},target ? (solution ? "NOSE CROSS TO AIM RING" : "TARGET OUT OF GUN RANGE")
                                         : "MMB: LOCK FOR LEAD + DROP",white);
}

void FlightWeaponHud::buildBombs(UiCanvas& canvas, const RenderView& view, const FlightWorld& world,
                                const BombImpact* aim) const
{
    if (!world.hasPylons() || view.width <= 0 || view.height <= 0) return;
    const float scale = std::min({view.width / 520.0f, view.height / 600.0f, 1.75f});
    const glm::vec2 size{view.width / scale, view.height / scale};
    canvas.setSize(size);
    const auto type = world.selectedBomb();
    if (type == BombType::empty)
    {
        text(canvas, {20, size.y - 128}, "BOMBS EMPTY", amber);
        return;
    }
    const auto name = bombPreset(type).name;
    char status[96];
    std::snprintf(status, sizeof(status), "BOMBS %d  %.*s   G: SELECT   B: DROP", world.bombsAboard(),
                  static_cast<int>(name.size()), name.data());
    text(canvas, {20, size.y - 128}, status, amber);
    if (!aim) return;

    const auto projected = project(view, size, aim->point);
    if (projected)
    {
        constexpr std::array outline{glm::vec2{0, -12}, glm::vec2{12, 0}, glm::vec2{0, 12}, glm::vec2{-12, 0}};
        for (std::size_t i = 0; i < outline.size(); ++i)
            line(canvas, *projected + outline[i], *projected + outline[(i + 1) % outline.size()], amber);
        char time[32];
        std::snprintf(time, sizeof(time), "BOMB %.1f S", aim->seconds);
        text(canvas, *projected + glm::vec2{16, 6}, time, amber);
        return;
    }

    const auto clip = view.viewProjection() * glm::vec4{aim->point, 1.0f};
    glm::vec2 direction{clip.x * size.x, -clip.y * size.y};
    if (glm::length(direction) < 0.001f) direction = {0, 1};
    direction = glm::normalize(direction);
    const auto half = size * 0.5f - glm::vec2{40, 76};
    const auto offset = direction / std::max(std::abs(direction.x) / half.x, std::abs(direction.y) / half.y);
    const auto tip = size * 0.5f + offset;
    const glm::vec2 side{-direction.y, direction.x};
    line(canvas, tip, tip - direction * 10.0f + side * 6.0f, amber);
    line(canvas, tip, tip - direction * 10.0f - side * 6.0f, amber);
    text(canvas, tip - direction * 26.0f - glm::vec2{16, 6}, "BOMB", amber);
}
