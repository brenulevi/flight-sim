#include "aircraft_workshop.h"

#include <algorithm>
#include <cmath>

#include "aircraft_editor_style.h"
#include "ui/ui_canvas.h"

using namespace workshop;

void AircraftWorkshop::buildInspector(const Layout& placement)
{
    const auto size = placement.size;
    const float x = size.x - rightWidth + 10;
    const float width = rightWidth - 20;
    float y = 62;
    const auto& layout = blueprint_->layout();
    const auto add = [&](Bounds bounds, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({bounds, std::move(label), {}, std::move(action)});
        auto& button = buttons_.back();
        button.small = true;
        return button;
    };
    const auto line = [&](std::string text, glm::vec4 color = ink, float scale = 1.0f) {
        labels_.push_back({{x, y}, std::move(text), color, scale});
        y += 16;
    };

    if (mode_ == Mode::parts)
    {
        const auto& data = report_ ? *report_ : report();
        if (tool_ == Tool::module)
        {
            const auto& info = moduleModels[moduleModel_];
            line(moveOrigin_ ? "MOVING" : "PLACING", muted);
            line(std::string(info.name), accent, 1.2f);
            line(moduleDetail(info));
            constexpr std::array<const char*, 3> lengthAxes{"Z", "X", "Y"};
            line(format("LENGTH ALONG %s   R TURNS", lengthAxes[moduleOrientation_]), muted);
            y += 6;
        }
        else if (selectedModule_ && *selectedModule_ < layout.modules.size())
        {
            const auto index = *selectedModule_;
            const auto& module = layout.modules[index];
            line("SELECTED PART", muted);
            line(std::string(module.info().name), accent, 1.2f);
            line(moduleDetail(module.info()));
            const auto extent = module.size();
            line(format("%d X %d X %d CELLS", extent.x, extent.y, extent.z), muted);
            if (module.kind() == ModuleKind::engine) line("POWERS EVERY PROPELLER", muted);
            if (module.kind() == ModuleKind::ammo) line("A HIT SETS OFF THE ROUNDS", muted);
            if (module.kind() == ModuleKind::fuel) line("A HIT LEAKS, MAY CATCH FIRE", muted);
            if (module.kind() == ModuleKind::pilot) line("ANY HIT ENDS THE FLIGHT", muted);
            const float third = (width - 8) / 3;
            add({{x, y}, {third, 24}}, "TURN", [this, index] { turnModule(index); }).enabled = module.kind() != ModuleKind::pilot;
            add({{x + third + 4, y}, {third, 24}}, "MOVE", [this, index] { pickUpModule(index); }).hint = "G";
            add({{x + 2 * (third + 4), y}, {third, 24}}, "DELETE", [this] { deleteSelection(); });
            y += 34;
        }
        else if (selectedPropeller_ && *selectedPropeller_ < layout.propellers.size())
        {
            const auto index = *selectedPropeller_;
            line("SELECTED PART", muted);
            line(format("PROPELLER %zu", index + 1), accent, 1.2f);
            if (index < data.propellers.size())
                line(format("%.0f KW   %.1f KN STATIC", data.propellers[index].power / 1000, data.propellers[index].staticThrust / 1000));
            line("DRAG A RING TO TILT IT", muted);
            const float half = (width - 4) / 2;
            add({{x, y}, {half, 24}}, "REVERSE", [this, index] {
                beginEdit();
                blueprint_->propeller(index).direction *= -1.0f;
                edited();
            }).hint = "R";
            add({{x + half + 4, y}, {half, 24}}, "DELETE", [this] { deleteSelection(); });
            y += 34;
        }
        else if (selectedWheel_ && *selectedWheel_ < layout.wheels.size())
        {
            const auto index = *selectedWheel_;
            const auto& wheel = layout.wheels[index];
            line("SELECTED PART", muted);
            line(format("WHEEL %zu", index + 1), accent, 1.2f);
            line(format("STRUT %.2f M   [ ] CHANGE IT", wheel.strut));
            const auto strut = [this, index](float step) {
                beginEdit();
                auto& mount = blueprint_->wheel(index);
                mount.strut = std::clamp(mount.strut + step, 0.3f, 2.0f);
                edited();
            };
            add({{x, y}, {24, 24}}, "-", [strut] { strut(-0.05f); });
            add({{x + 28, y}, {24, 24}}, "+", [strut] { strut(0.05f); });
            auto& steer = add({{x + 56, y}, {58, 24}}, "STEER", [this, index] {
                beginEdit();
                blueprint_->wheel(index).steerable = !blueprint_->wheel(index).steerable;
                edited();
            });
            steer.active = wheel.steerable;
            auto& brake = add({{x + 118, y}, {58, 24}}, "BRAKE", [this, index] {
                beginEdit();
                blueprint_->wheel(index).brakes = !blueprint_->wheel(index).brakes;
                edited();
            });
            brake.active = wheel.brakes;
            add({{x + 180, y}, {width - 180, 24}}, "DELETE", [this] { deleteSelection(); });
            y += 34;
        }
        else
        {
            line("INSTALLED", muted);
            line(format("%zu ENGINE%s   %zu PROPELLER%s", layout.moduleCount(ModuleKind::engine), layout.moduleCount(ModuleKind::engine) == 1 ? "" : "S",
                        layout.propellers.size(), layout.propellers.size() == 1 ? "" : "S"));
            line(format("%zu TANK%s   %zu AMMO BOX%s", layout.moduleCount(ModuleKind::fuel), layout.moduleCount(ModuleKind::fuel) == 1 ? "" : "S",
                        layout.moduleCount(ModuleKind::ammo), layout.moduleCount(ModuleKind::ammo) == 1 ? "" : "ES"));
            line(format("%zu WHEEL%s   PILOT %s", layout.wheels.size(), layout.wheels.size() == 1 ? "" : "S", layout.pilot() ? "ABOARD" : "MISSING"),
                 layout.pilot() ? ink : caution);
            y += 6;
        }
    }

    labels_.push_back({{x, y + 3}, format("ANALYSIS   PREVIEW AOA %+.0f", previewAlpha_), muted, 1.0f});
    add({{x + width - 52, y}, {24, 18}}, "-", [this] { previewAlpha_ = std::max(previewAlpha_ - 1, -10.0f); });
    add({{x + width - 24, y}, {24, 18}}, "+", [this] { previewAlpha_ = std::min(previewAlpha_ + 1, 20.0f); });
    dataTop_ = y + 26;
}

void AircraftWorkshop::drawData(UiCanvas& canvas, glm::vec2 at, float width, float bottom) const
{
    const auto& data = report_ ? *report_ : report();
    float y = at.y;
    const auto row = [&](const std::string& value, glm::vec4 color = ink) {
        canvas.text({at.x, y}, value, 1.0f, color);
        y += 16;
    };
    row(format(data.mass < 100 ? "DRY MASS %.1f KG   %zu VOXELS" : "DRY MASS %.0f KG   %zu VOXELS", data.mass, data.voxels), massColor);
    row(format("CG       X%+.2f Y%+.2f Z%+.2f", data.centerOfMass.x, data.centerOfMass.y, data.centerOfMass.z), massColor);
    y += 4;
    row(format("WING     %.1f M2  SPAN %.1f M", data.wingArea, data.span));
    row(format("ASPECT   %.1f   LOADING %.0f KG/M2", data.aspectRatio, data.wingLoading));
    row(format("STALL    %.0f KM/H", data.stallSpeed * 3.6f), data.stallSpeed * 3.6f > 160 ? caution : ink);
    row(format("POWER    %.0f KW  %zu PROPELLER%s", data.enginePower / 1000, data.propellers.size(), data.propellers.size() == 1 ? "" : "S"),
        data.enginePower > 0 ? thrustColor : muted);
    row(format("THRUST   %.1f KN   T/W %.2f", data.staticThrust / 1000, data.thrustToWeight),
        data.thrustToWeight < 0.2f ? caution : thrustColor);
    row(format("FUEL     %d L   AMMO %d", data.fuelCapacity, data.ammoCapacity), data.fuelCapacity ? ink : caution);
    y += 4;
    if (data.neutralPoint)
    {
        const auto margin = data.staticMargin * 100;
        row(format("NEUTRAL  Z%+.2f  MARGIN %.0f%%", data.neutralPoint->z, margin),
            margin < 0 ? danger : margin > 70 ? caution : neutralColor);
        row(margin < 0 ? "PITCH UNSTABLE: MOVE CG FORWARD" : margin < 5 ? "MARGINAL PITCH STABILITY" : "PITCH STABLE",
            margin < 0 ? danger : margin < 5 ? caution : good);
    }
    else row("NEUTRAL  NO LIFT", muted);
    if (const auto pressure = centerOfPressure(data.model, glm::radians(previewAlpha_)))
        row(format("PRESSURE Z%+.2f AT %+.0f DEG", pressure->z, previewAlpha_), pressureColor);
    if (data.trimCommand)
        row(format("TRIM     %+.0f%% PITCH AT 1.3 VS", *data.trimCommand * 100), std::abs(*data.trimCommand) > 0.9f ? danger : ink);
    y += 4;
    canvas.text({at.x, y}, "AUTHORITY AT 150 KM/H  RAD/S2", 1.0f, muted);
    y += 15;
    for (int axis = 0; axis < 3; ++axis)
    {
        const float value = data.authority[axis];
        canvas.text({at.x, y}, axisWords[static_cast<std::size_t>(axis)], 1.0f, ink);
        const float bar = width - 100;
        canvas.rectangle({at.x + 46, y}, {bar, 9}, inactive);
        const float fill = std::clamp(value / (axis == 1 ? 20.0f : 4.0f), 0.0f, 1.0f);
        canvas.rectangle({at.x + 46, y}, {bar * fill, 9}, value < 0.15f ? danger : value < 0.5f ? caution : good);
        canvas.text({at.x + 52 + bar, y}, format("%.1f", value), 1.0f, muted);
        y += 14;
    }
    y += 6;
    canvas.text({at.x, y}, data.warnings.empty() ? "READY TO FLY" : "CHECKS", 1.1f, data.warnings.empty() ? good : caution);
    y += 17;
    for (const auto& warning : data.warnings)
    {
        if (y > bottom - 14) break;
        const bool advice = warning.starts_with("NO WHEELS") || warning.starts_with("NO ENGINE") || warning.starts_with("NOSE") ||
                            warning.starts_with("NO FUEL");
        canvas.text({at.x, y}, warning, 1.0f, advice ? caution : danger);
        y += 14;
    }
}
