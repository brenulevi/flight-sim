#pragma once

// Shared look and layout of the aircraft workshop (aircraft_editor_*.cpp only).

#include <array>
#include <cstdio>
#include <string>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include "aircraft_workshop_types.h"
#include "flight/aircraft_blueprint.h"
#include "platform/input.h"

namespace workshop
{
    constexpr glm::vec2 designSize{1100, 700};
    constexpr float topHeight = 52.0f;
    constexpr float leftWidth = 220.0f;
    constexpr float panelX = 10.0f;
    constexpr float panelWidth = leftWidth - 2 * panelX;
    constexpr float rightWidth = 270.0f;
    constexpr float statusHeight = 42.0f;
    constexpr float viewBarHeight = 30.0f;
    constexpr glm::vec2 chooserSize{460, 226}; // The engine chooser for a new design.
    constexpr float initialAzimuth = 0.6108652f;  // 35 degrees.
    constexpr float initialElevation = 0.4886922f; // 28 degrees.
    constexpr float initialDistance = 15.0f;
    constexpr auto blueprintFile = "aircraft.wings";

    constexpr glm::vec4 backdrop{0.040f, 0.075f, 0.098f, 1};
    constexpr glm::vec4 surface{0.062f, 0.105f, 0.13f, 1};
    constexpr glm::vec4 inactive{0.102f, 0.165f, 0.19f, 1};
    constexpr glm::vec4 hovered{0.13f, 0.22f, 0.26f, 1};
    constexpr glm::vec4 selected{0.13f, 0.31f, 0.33f, 1};
    constexpr glm::vec4 ink{0.88f, 0.95f, 0.96f, 1};
    constexpr glm::vec4 muted{0.58f, 0.73f, 0.76f, 1};
    constexpr glm::vec4 disabled{0.32f, 0.42f, 0.46f, 1};
    constexpr glm::vec4 accent{0.48f, 0.92f, 0.91f, 1};
    constexpr glm::vec4 rule{0.31f, 0.43f, 0.48f, 1};
    constexpr glm::vec4 good{0.55f, 0.92f, 0.55f, 1};
    constexpr glm::vec4 caution{1.0f, 0.75f, 0.30f, 1};
    constexpr glm::vec4 danger{1.0f, 0.41f, 0.41f, 1};
    constexpr glm::vec4 massColor{1.0f, 0.79f, 0.28f, 1};
    constexpr glm::vec4 neutralColor{0.40f, 0.85f, 1.0f, 1};
    constexpr glm::vec4 pressureColor{0.55f, 1.0f, 0.55f, 1};
    constexpr glm::vec4 thrustColor{1.0f, 0.55f, 0.27f, 1};
    constexpr glm::vec4 gearColor{0.62f, 0.72f, 1.0f, 1};
    constexpr glm::vec4 hingeColor{0.86f, 0.64f, 1.0f, 1};

    constexpr std::array<glm::vec3, static_cast<std::size_t>(BlockType::count)> blockColors{
        glm::vec3{0.55f, 0.60f, 0.66f}, glm::vec3{0.95f, 0.85f, 0.35f}, glm::vec3{0.35f, 0.80f, 0.75f},
        glm::vec3{0.90f, 0.35f, 0.25f}, glm::vec3{0.30f, 0.30f, 0.34f}, glm::vec3{0.55f, 0.80f, 0.98f},
        glm::vec3{0.56f, 0.62f, 0.26f}, glm::vec3{0.98f, 0.58f, 0.16f}, glm::vec3{0.88f, 0.76f, 0.62f}};
    constexpr std::array<glm::vec3, 8> groupColors{
        glm::vec3{1.0f, 0.55f, 0.25f}, glm::vec3{0.35f, 0.75f, 1.0f}, glm::vec3{0.95f, 0.40f, 0.80f},
        glm::vec3{0.55f, 0.95f, 0.35f}, glm::vec3{1.0f, 0.85f, 0.25f}, glm::vec3{0.70f, 0.50f, 1.0f},
        glm::vec3{0.25f, 0.95f, 0.85f}, glm::vec3{1.0f, 0.45f, 0.45f}};
    constexpr std::array<const char*, 3> axisLetters{"P", "R", "Y"};
    constexpr std::array<const char*, 3> axisWords{"PITCH", "ROLL", "YAW"};
    constexpr std::array<const char*, 3> cutNames{"X", "Y", "Z"};
    constexpr std::array<const char*, 4> modeNames{"STRUCTURE", "PARTS", "CONTROLS", "LOADOUT"};
    constexpr std::array<const char*, 4> kindNames{"ENGINES", "AMMUNITION", "FUEL TANKS", "CREW"};

    // The blocks a brush can paint, in key order 1-5.
    constexpr std::array buildBlocks{BlockType::frame, BlockType::wing, BlockType::stabilizer, BlockType::ballast, BlockType::canopy};

    struct ToolInfo
    {
        Tool tool;
        Mode mode;
        int key;
        const char* label;
        const char* shortcut;
        const char* help;
    };

    constexpr std::array<ToolInfo, 14> tools{{
        {Tool::place, Mode::structure, GLFW_KEY_V, "PLACE", "V", "CLICK OR DRAG TO BUILD   RIGHT CLICK ERASES   ALT CLICK PICKS A BLOCK"},
        {Tool::erase, Mode::structure, GLFW_KEY_E, "ERASE", "E", "CLICK OR DRAG TO REMOVE VOXELS   PARTS ARE LEFT ALONE"},
        {Tool::paint, Mode::structure, GLFW_KEY_C, "PAINT", "C", "DRAG TO RECOLOR   SHIFT DRAG CHANGES THE BLOCK TYPE"},
        {Tool::line, Mode::structure, GLFW_KEY_L, "LINE", "L", "CLICK TWO POINTS TO DRAW A LINE   RIGHT CLICK TWO VOXELS TO CUT ONE"},
        {Tool::box, Mode::structure, GLFW_KEY_B, "BOX", "B", "LEFT CLICK TWO CORNERS TO FILL   RIGHT CLICK TWO VOXELS TO CLEAR"},
        {Tool::fill, Mode::structure, GLFW_KEY_F, "FILL", "F", "CLICK TO RECOLOR A CONNECTED REGION   SHIFT CLICK CHANGES ITS BLOCK TYPE"},
        {Tool::select, Mode::structure, GLFW_KEY_S, "SELECT", "S", "CLICK TWO CORNERS   ARROWS AND PGUP PGDN MOVE   CTRL COPIES   DELETE CLEARS"},
        {Tool::pointer, Mode::parts, GLFW_KEY_V, "SELECT", "V", "CLICK A PART TO SELECT IT   DRAG A RING TO TILT PROPELLERS AND WHEELS"},
        {Tool::propeller, Mode::parts, GLFW_KEY_N, "PROPELLER", "N", "CLICK A FACE TO MOUNT A PROPELLER   IT PULLS AWAY FROM THE FACE"},
        {Tool::wheel, Mode::parts, GLFW_KEY_W, "WHEEL", "W", "CLICK A FACE TO MOUNT A WHEEL BELOW IT   RIGHT CLICK REMOVES"},
        {Tool::pylon, Mode::parts, GLFW_KEY_B, "PYLON", "B", "CLICK AN UNDERSIDE FACE TO MOUNT A PYLON   RIGHT CLICK REMOVES   CHOOSE BOMBS IN LOADOUT"},
        {Tool::pointer, Mode::controls, GLFW_KEY_V, "SELECT", "V", "CLICK A SURFACE TO SELECT ITS GROUP   DRAG A RING TO SET ITS NEUTRAL ANGLE"},
        {Tool::assign, Mode::controls, GLFW_KEY_G, "ASSIGN", "G", "DRAG OVER VOXELS TO ADD THEM TO THE SELECTED GROUP   RIGHT DRAG RELEASES"},
        {Tool::hinge, Mode::controls, GLFW_KEY_H, "HINGE", "H", "CLICK TWO VOXELS FOR A MANUAL HINGE   AUTO HINGE RESTORES THE FITTED ONE"},
    }};

    template <class... Values>
    std::string format(const char* pattern, Values... values)
    {
        char text[160];
        std::snprintf(text, sizeof(text), pattern, values...);
        return text;
    }

    inline std::string moduleDetail(const ModuleModel& model)
    {
        const auto size = model.size;
        const float mass = static_cast<float>(size.x * size.y * size.z) * blockInfo[static_cast<std::size_t>(moduleBlockType(model.kind))].mass;
        switch (model.kind)
        {
        case ModuleKind::engine: return format("%.0f KW  %.0f KG", model.value / 1000, mass);
        case ModuleKind::ammo: return format("%.0f ROUNDS  %.0f KG", model.value, mass);
        case ModuleKind::fuel: return format("%.0f L  %.0f KG DRY", model.value, mass);
        default: return format("%.0f KG", mass);
        }
    }
}
