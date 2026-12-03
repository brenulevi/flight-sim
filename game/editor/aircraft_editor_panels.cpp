#include "aircraft_workshop.h"

#include <algorithm>
#include <cmath>
#include <tuple>

#include <glm/gtc/constants.hpp>

#include "aircraft_editor_style.h"
#include "flight/airplane_mesh.h"
#include "rendering/render_view.h"
#include "ui/ui_canvas.h"

using namespace workshop;

namespace
{
    constexpr std::array<std::pair<Tool, int>, 13> toolIcons{{
        {Tool::place, 1}, {Tool::erase, 2}, {Tool::paint, 3}, {Tool::line, 4}, {Tool::box, 5}, {Tool::fill, 6},
        {Tool::select, 7}, {Tool::pointer, 8}, {Tool::propeller, 9}, {Tool::wheel, 10}, {Tool::assign, 11},
        {Tool::hinge, 12}, {Tool::module, 0}}};
}

bool AircraftWorkshop::Bounds::contains(glm::vec2 point) const
{
    return glm::all(glm::greaterThanEqual(point, position)) && glm::all(glm::lessThan(point, position + size));
}

AircraftWorkshop::Layout AircraftWorkshop::layout(glm::vec2 windowSize) const
{
    const auto ratios = windowSize / designSize;
    const float scale = std::min(ratios.x, ratios.y);
    const auto size = windowSize / scale;
    return {scale, size, {{leftWidth, topHeight}, {size.x - leftWidth - rightWidth, size.y - topHeight - statusHeight}}};
}

std::optional<glm::vec2> AircraftWorkshop::buttonCenter(std::string_view label, std::size_t nth) const
{
    for (const auto& button : buttons_)
        if (button.label == label && nth-- == 0)
            return button.enabled ? std::optional{button.bounds.position + button.bounds.size * 0.5f} : std::nullopt;
    return std::nullopt;
}

void AircraftWorkshop::buildButtons(const Layout& placement)
{
    buttons_.clear();
    labels_.clear();
    marks_.clear();
    const auto size = placement.size;

    // File and history.
    float x = size.x - 10;
    const auto top = [&](std::string label, std::function<void()> action) -> Button& {
        const float width = static_cast<float>(label.size()) * 7.0f + 26.0f;
        x -= width;
        buttons_.push_back({{{x, 12}, {width, 28}}, std::move(label), {}, std::move(action)});
        x -= 6;
        return buttons_.back();
    };
    top("TEST FLY", [this] {
        if (report().flightReady) requestedFlight_ = true;
        else message_ = report().warnings.empty() ? "THE DESIGN IS NOT READY" : report().warnings.front();
    }).primary = true;
    top("REDO", [this] { redo(); }).enabled = !redo_.empty();
    top("UNDO", [this] { undo(); }).enabled = !undo_.empty();
    top("SAVE", [this] {
        try
        {
            blueprint_->save(blueprintFile);
            message_ = "SAVED AIRCRAFT.WINGS";
        }
        catch (const std::exception&) { message_ = "COULD NOT SAVE AIRCRAFT.WINGS"; }
    });
    top("LOAD", [this] {
        try { replaceDesign(AircraftBlueprint::load(blueprintFile), "LOADED AIRCRAFT.WINGS"); }
        catch (const std::exception&) { message_ = "AIRCRAFT.WINGS MISSING OR INVALID"; }
    });
    top("STOCK", [this] { replaceDesign(AircraftBlueprint::stock(), "STOCK AIRPLANE LOADED   UNDO TO GO BACK"); });
    top(confirmNew_ ? "CONFIRM NEW" : "NEW", [this] {
        if (!confirmNew_)
        {
            confirmNew_ = true;
            message_ = "CLICK CONFIRM NEW TO START A NEW DESIGN   UNDO CAN BRING THIS ONE BACK";
            return;
        }
        confirmNew_ = false;
        choosingEngine_ = true;
    }).active = confirmNew_;

    // Modes.
    for (std::size_t i = 0; i < modeNames.size(); ++i)
    {
        const auto mode = static_cast<Mode>(i);
        auto& tab = buttons_.emplace_back(Button{{{170 + static_cast<float>(i) * 100, 12}, {96, 28}}, modeNames[i], {},
                                                 [this, mode] { setMode(mode); }});
        tab.active = mode_ == mode;
    }

    constexpr float panelTop = 62;
    switch (mode_)
    {
    case Mode::structure: buildStructurePanel(panelTop); break;
    case Mode::parts: buildPartsPanel(panelTop); break;
    case Mode::controls: buildControlsPanel(panelTop); break;
    case Mode::loadout: buildLoadoutPanel(panelTop); break;
    }
    buildInspector(placement);
    buildViewBar(placement);
    modalStart_ = buttons_.size();
    if (choosingEngine_) buildEngineChooser(placement);
}

AircraftWorkshop::Button& AircraftWorkshop::addButton(Bounds bounds, std::string label, std::function<void()> action)
{
    return buttons_.emplace_back(Button{bounds, std::move(label), {}, std::move(action)});
}

void AircraftWorkshop::buildToolBar(float& y)
{
    labels_.push_back({{panelX, y}, "TOOLS", muted, 1.0f});
    y += 14;
    constexpr float column = (panelWidth - 4) / 2;
    std::size_t slot = 0;
    const auto gridBounds = [&] {
        const Bounds bounds{{panelX + static_cast<float>(slot % 2) * (column + 4), y + static_cast<float>(slot / 2) * 31}, {column, 28}};
        ++slot;
        return bounds;
    };
    for (const auto& info : tools)
    {
        if (info.mode != mode_) continue;
        auto& button = addButton(gridBounds(), info.label, [this, tool = info.tool] { selectTool(tool); });
        button.icon = static_cast<Icon>(std::ranges::find(toolIcons, info.tool, &std::pair<Tool, int>::first)->second);
        button.hint = info.shortcut;
        button.active = tool_ == info.tool;
    }
    if (mode_ == Mode::controls)
    {
        auto& test = addButton(gridBounds(), "TEST", [this] {
            testing_ = !testing_;
            testTime_ = 0;
            message_ = testing_ ? "MOVING EACH CONTROL AXIS IN TURN   P TO STOP" : "";
        });
        test.hint = "P";
        test.active = testing_;
        test.icon = Icon::test;
    }
    auto& mirror = addButton(gridBounds(), "MIRROR", [this] { mirror_ = !mirror_; });
    mirror.icon = Icon::mirror;
    mirror.hint = "M";
    mirror.active = mirror_;
    y += static_cast<float>((slot + 1) / 2) * 31 + (mode_ == Mode::parts ? 8 : 6);
}

void AircraftWorkshop::buildViewBar(const Layout& placement)
{
    const auto& viewport = placement.viewport;
    const float y = viewport.position.y + viewport.size.y - viewBarHeight + 4;
    float x = viewport.position.x + 8;
    const auto add = [&](float width, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({{{x, y}, {width, 22}}, std::move(label), {}, std::move(action)});
        x += width + 3;
        auto& button = buttons_.back();
        button.small = true;
        return button;
    };
    const std::array<std::pair<const char*, View>, 3> views{{{"PAINT", View::paint}, {"BLOCKS", View::blocks}, {"GROUPS", View::groups}}};
    for (const auto& [label, view] : views)
        add(48, label, [this, view = view] {
            view_ = view;
            meshesDirty_ = true;
        }).active = view_ == view;
    x += 6;
    auto& overlay = add(60, "OVERLAY", [this] { overlay_ = !overlay_; });
    overlay.active = overlay_;
    x += 6;
    add(42, "NO CUT", [this] {
        cutAxis_.reset();
        meshesDirty_ = true;
    }).active = !cutAxis_;
    for (int axis = 0; axis < 3; ++axis)
        add(42, std::string("CUT ") + cutNames[static_cast<std::size_t>(axis)], [this, axis] {
            if (cutAxis_ != axis) cutLayer_ = AircraftBlueprint::size[axis] / 2 - 1;
            cutAxis_ = axis;
            meshesDirty_ = true;
            message_ = "THE CUT HIDES EVERYTHING BEYOND IT   , AND . MOVE IT";
        }).active = cutAxis_ == axis;
    for (const auto& [label, step] : {std::pair{"<", -1}, std::pair{">", 1}})
        add(20, label, [this, step = step] {
            if (!cutAxis_) return;
            cutLayer_ = std::clamp(cutLayer_ + step, 0, AircraftBlueprint::size[*cutAxis_] - 1);
            meshesDirty_ = true;
        }).enabled = cutAxis_.has_value();
    x += 6;
    const std::array<std::tuple<const char*, float, float>, 3> cameras{{
        {"TOP", glm::pi<float>(), 1.50f}, {"FRONT", 0.0f, 0.04f}, {"SIDE", glm::half_pi<float>(), 0.04f}}};
    for (const auto& [label, azimuth, elevation] : cameras)
        add(40, label, [this, azimuth = azimuth, elevation = elevation] { frameCamera(azimuth, elevation); });
}

void AircraftWorkshop::buildEngineChooser(const Layout& placement)
{
    const auto corner = (placement.size - chooserSize) * 0.5f;
    const float width = (chooserSize.x - 36) / 2;
    std::size_t slot = 0;
    for (std::size_t model = 0; model < moduleModels.size(); ++model)
    {
        const auto& info = moduleModels[model];
        if (info.kind != ModuleKind::engine) continue;
        const glm::vec2 at = corner + glm::vec2{16 + static_cast<float>(slot % 2) * (width + 4), 64 + static_cast<float>(slot / 2) * 52};
        auto& card = buttons_.emplace_back(Button{{at, {width, 46}}, std::string(info.name), {},
                                                  [this, model] { startDesign(static_cast<std::uint8_t>(model)); }});
        card.card = true;
        card.detail = moduleDetail(info);
        card.swatch = glm::vec4{AirplaneMesh::paintColors[info.color], 1};
        ++slot;
    }
    const float y = corner.y + 64 + static_cast<float>((slot + 1) / 2) * 52 + 8;
    buttons_.push_back({{{corner.x + 16, y}, {width, 28}}, "GLIDER", {}, [this] { startDesign(std::nullopt); }});
    buttons_.push_back({{{corner.x + 20 + width, y}, {width, 28}}, "CANCEL", {}, [this] { choosingEngine_ = false; }});
}

void AircraftWorkshop::drawButton(UiCanvas& canvas, const Button& button) const
{
    const auto p = button.bounds.position;
    const auto size = button.bounds.size;
    const bool over = button.enabled && button.bounds.contains(pointer_);
    glm::vec4 fill = button.active ? selected : over ? hovered : inactive;
    if (button.primary) fill = over ? glm::vec4{0.62f, 1.0f, 0.98f, 1} : accent;
    canvas.rectangle(p, size, fill);
    if (button.active && !button.primary) canvas.rectangle(p + glm::vec2{0, size.y - 2}, {size.x, 2}, accent);
    const auto color = button.primary ? glm::vec4{0.04f, 0.10f, 0.12f, 1} : !button.enabled ? disabled : button.active ? accent : ink;
    if (button.card)
    {
        canvas.rectangle(p + glm::vec2{4, 4}, {5, size.y - 8}, button.swatch);
        canvas.text(p + glm::vec2{14, 4}, button.label, 1.0f, color);
        canvas.text(p + glm::vec2{14, size.y - 14}, button.detail, 1.0f, button.enabled ? muted : disabled);
        return;
    }
    float textX = p.x + 7;
    if (button.swatch.a > 0)
    {
        if (button.label.empty())
        {
            canvas.rectangle(p + glm::vec2{3}, size - glm::vec2{6}, button.swatch);
            return;
        }
        canvas.rectangle(p + glm::vec2{4, 4}, {12, size.y - 8}, button.swatch);
        textX += 14;
    }
    if (button.icon != Icon::none)
    {
        const auto at = p + glm::vec2{6, (size.y - 14) * 0.5f};
        const auto line = [&](glm::vec2 a, glm::vec2 b) { canvas.line(at + a, at + b, 1.4f, color); };
        const auto circle = [&](glm::vec2 c, float r) { canvas.circle(at + c, r, 1.4f, color, 12); };
        const auto rect = [&](glm::vec2 a, glm::vec2 b) {
            line(a, {b.x, a.y}); line({b.x, a.y}, b); line(b, {a.x, b.y}); line({a.x, b.y}, a);
        };
        switch (button.icon)
        {
        case Icon::place: rect({1, 1}, {13, 13}); line({4, 7}, {10, 7}); line({7, 4}, {7, 10}); break;
        case Icon::erase: line({1, 9}, {8, 2}); line({8, 2}, {13, 7}); line({13, 7}, {7, 13}); line({7, 13}, {1, 9}); break;
        case Icon::paint: rect({2, 1}, {12, 6}); line({12, 3.5f}, {14, 3.5f}); line({14, 3.5f}, {14, 8}); line({14, 8}, {7, 8}); line({7, 8}, {7, 13}); break;
        case Icon::line: line({1, 13}, {13, 1}); circle({1.5f, 12.5f}, 1.5f); circle({12.5f, 1.5f}, 1.5f); break;
        case Icon::box: rect({1, 4}, {10, 13}); line({1, 4}, {4, 1}); line({10, 4}, {13, 1}); line({4, 1}, {13, 1}); line({13, 1}, {13, 10}); line({10, 13}, {13, 10}); break;
        case Icon::fill: line({2, 6}, {7, 1}); line({7, 1}, {12, 6}); line({12, 6}, {7, 11}); line({7, 11}, {2, 6}); line({12, 9}, {12, 13}); break;
        case Icon::select: for (float i = 1; i < 13; i += 4) { line({i, 1}, {i + 2, 1}); line({i, 13}, {i + 2, 13}); line({1, i}, {1, i + 2}); line({13, i}, {13, i + 2}); } break;
        case Icon::pointer: line({2, 1}, {2, 12}); line({2, 12}, {5, 9}); line({5, 9}, {9, 13}); line({5, 9}, {9, 8}); line({9, 8}, {2, 1}); break;
        case Icon::propeller: circle({7, 7}, 1.6f); line({7, 5}, {5, 0}); line({7, 5}, {9, 0}); line({7, 9}, {5, 14}); line({7, 9}, {9, 14}); break;
        case Icon::wheel: circle({7, 8}, 5); circle({7, 8}, 1.4f); break;
        case Icon::assign: line({1, 10}, {9, 10}); line({9, 10}, {13, 5}); circle({9, 10}, 1.5f); break;
        case Icon::hinge: circle({7, 7}, 2); line({1, 4}, {4, 6}); line({1, 10}, {4, 8}); line({10, 6}, {13, 4}); line({10, 8}, {13, 10}); break;
        case Icon::mirror: line({7, 1}, {7, 13}); line({5, 3}, {1, 10}); line({1, 10}, {5, 10}); line({9, 3}, {13, 10}); line({13, 10}, {9, 10}); break;
        case Icon::test: line({1, 3}, {13, 3}); line({1, 10}, {13, 10}); line({5, 1}, {5, 5}); line({9, 8}, {9, 12}); break;
        default: break;
        }
        textX += 16;
    }
    const float textScale = button.small ? 1.0f : 1.1f;
    const auto textSize = canvas.measureText(button.label, textScale);
    const bool centered = button.icon == Icon::none && button.swatch.a == 0;
    const glm::vec2 textAt{centered ? p.x + (size.x - textSize.x) * 0.5f : textX, p.y + (size.y - textSize.y) * 0.5f};
    canvas.text(textAt, button.label, textScale, color);
    if (!button.hint.empty() && !button.primary)
    {
        const auto hintSize = canvas.measureText(button.hint, 0.9f);
        const glm::vec2 badge{p.x + size.x - hintSize.x - 6, p.y + (size.y - hintSize.y) * 0.5f};
        canvas.text(badge, button.hint, 0.9f, button.enabled ? muted : disabled);
    }
}

void AircraftWorkshop::draw(UiCanvas& canvas, const RenderView& view) const
{
    if (view.width <= 0 || view.height <= 0) return;
    const auto placement = layout({static_cast<float>(view.width), static_cast<float>(view.height)});
    canvas.setSize(placement.size);
    drawOverlay(canvas, view, placement);
    drawGizmos(canvas, placement);
    const auto size = placement.size;

    canvas.rectangle({0, 0}, {size.x, topHeight}, backdrop);
    canvas.rectangle({0, topHeight - 1}, {size.x, 1}, rule);
    canvas.rectangle({0, topHeight}, {leftWidth, size.y - topHeight}, surface);
    canvas.rectangle({leftWidth - 1, topHeight}, {1, size.y - topHeight}, rule);
    canvas.rectangle({size.x - rightWidth, topHeight}, {rightWidth, size.y - topHeight}, surface);
    canvas.rectangle({size.x - rightWidth, topHeight}, {1, size.y - topHeight}, rule);
    canvas.rectangle({leftWidth, size.y - statusHeight}, {size.x - leftWidth - rightWidth, statusHeight}, backdrop);
    canvas.text({16, 17}, "WORKSHOP", 2.1f, ink);

    const std::size_t modal = choosingEngine_ ? modalStart_ : buttons_.size();
    for (std::size_t i = 0; i < modal; ++i) drawButton(canvas, buttons_[i]);
    for (const auto& label : labels_) canvas.text(label.at, label.text, label.scale, label.color);
    for (const auto& [at, color] : marks_) canvas.rectangle(at, {6, 10}, color);
    drawData(canvas, {size.x - rightWidth + 10, dataTop_}, rightWidth - 20, size.y);

    // Status: what is under the cursor, then the current hint.
    std::string info;
    if (hover_)
    {
        const auto value = blueprint_->voxel(hover_->cell);
        const auto group = blueprint_->group(hover_->cell);
        const auto point = blueprint_->center(hover_->cell);
        const auto& layout = blueprint_->layout();
        std::string owner = group && group <= layout.controls.size() ? layout.controls[group - 1].name : "FIXED";
        if (const auto module = blueprint_->moduleAt(hover_->cell)) owner = std::string(layout.modules[*module].info().name);
        info = format("%s  COLOR %d  %s  X%+.2f Y%+.2f Z%+.2f", std::string(voxelInfo(value).name).c_str(), voxelColor(value),
                      owner.c_str(), point.x, point.y, point.z);
    }
    else if (mode_ == Mode::structure)
    {
        const auto& name = blockInfo[static_cast<std::size_t>(block_)].name;
        info = format("BUILDING WITH %s   BRUSH %d %s   MIRROR %s", std::string(name).c_str(), brushRadius_ * 2 + 1,
                      sphereBrush_ ? "SPHERE" : "CUBE", mirror_ ? "ON" : "OFF");
    }
    else info = format("%s MODE   TAB SWITCHES MODES", modeNames[static_cast<std::size_t>(mode_)]);
    if (cutAxis_) info += format("   CUT %s %d", cutNames[static_cast<std::size_t>(*cutAxis_)], cutLayer_);
    if (testing_)
    {
        const int which = static_cast<int>(std::fmod(testTime_, 4.5f) / 1.5f);
        info = std::string("TESTING ") + axisWords[static_cast<std::size_t>(std::clamp(which, 0, 2))];
    }
    canvas.text({leftWidth + 12, size.y - statusHeight + 8}, info, 1.0f, accent);
    canvas.text({leftWidth + 12, size.y - statusHeight + 24}, message_, 1.0f, ink);

    if (choosingEngine_)
    {
        canvas.rectangle({0, 0}, size, {0.0f, 0.02f, 0.03f, 0.72f});
        const auto corner = (size - chooserSize) * 0.5f;
        canvas.rectangle(corner, chooserSize, surface);
        canvas.rectangle(corner, {chooserSize.x, 2}, accent);
        canvas.text(corner + glm::vec2{16, 16}, "CHOOSE AN ENGINE", 1.6f, ink);
        canvas.text(corner + glm::vec2{16, 40}, "THE NEW DESIGN STARTS FROM IT   BUILD AROUND IT", 1.0f, muted);
        for (std::size_t i = modalStart_; i < buttons_.size(); ++i) drawButton(canvas, buttons_[i]);
    }
}
