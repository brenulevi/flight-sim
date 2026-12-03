#include "aircraft_workshop.h"

#include <algorithm>

#include "aircraft_editor_style.h"
#include "flight/aircraft_weapon.h"
#include "flight/aircraft_bomb.h"

using namespace workshop;

void AircraftWorkshop::buildLoadoutPanel(float y)
{
    const auto& loadout = blueprint_->layout().loadout;
    labels_.push_back({{panelX, y}, "AMMUNITION", muted, 1.0f});
    y += 16;
    constexpr std::array types{AircraftAmmo::light, AircraftAmmo::standard, AircraftAmmo::heavy};
    const float typeWidth = (panelWidth - 8) / 3;
    for (std::size_t i = 0; i < types.size(); ++i)
    {
        const auto type = types[i];
        const auto& preset = aircraftAmmoPresets[static_cast<std::size_t>(type)];
        auto& button = addButton({{panelX + static_cast<float>(i) * (typeWidth + 4), y}, {typeWidth, 24}}, std::string(preset.label), [this, type] {
            auto selection = blueprint_->layout().loadout;
            selection.ammo = type;
            changeLoadout(selection);
        });
        button.active = type == loadout.ammo;
        button.small = true;
    }
    y += 32;

    const auto amount = [&](int current, int maximum, int step, std::optional<int> AircraftLoadout::* field) {
        const float width = (panelWidth - 20) / 6;
        std::size_t index = 0;
        const auto option = [&](std::string label, std::optional<int> value, bool enabled) {
            auto& button = addButton({{panelX + static_cast<float>(index++) * (width + 4), y}, {width, 24}}, std::move(label),
                               [this, field, value] {
                auto selection = blueprint_->layout().loadout;
                selection.*field = value;
                changeLoadout(selection);
            });
            button.small = true;
            button.enabled = enabled;
        };
        option("0", 0, (loadout.*field) != 0);
        option(format("-%d", step), std::max(0, current - step), current > 0);
        option("-1", std::max(0, current - 1), current > 0);
        option("+1", std::min(maximum, current + 1), current < maximum);
        option(format("+%d", step), std::min(maximum, current + step), current < maximum);
        option("MAX", std::nullopt, (loadout.*field).has_value());
        y += 30;
    };
    labels_.push_back({{panelX, y}, format("%d / %d ROUNDS", loadoutCapacity_.loadedRounds(loadout),
                                          loadoutCapacity_.maxRounds(loadout.ammo)), ink, 1.05f});
    y += 18;
    amount(loadoutCapacity_.loadedRounds(loadout), loadoutCapacity_.maxRounds(loadout.ammo), 100, &AircraftLoadout::rounds);
    labels_.push_back({{panelX, y + 2}, "AMMO BOXES SET THE SPACE", muted, 1.0f});
    labels_.push_back({{panelX, y + 16}, "LIGHT ROUNDS PACK DENSER", muted, 1.0f});
    y += 40;

    labels_.push_back({{panelX, y}, "FUEL", muted, 1.0f});
    y += 16;
    labels_.push_back({{panelX, y}, format("%d / %d LITERS", loadoutCapacity_.loadedFuel(loadout), loadoutCapacity_.fuelLiters), ink, 1.05f});
    y += 18;
    amount(loadoutCapacity_.loadedFuel(loadout), loadoutCapacity_.fuelLiters, 10, &AircraftLoadout::fuelLiters);
    labels_.push_back({{panelX, y + 2}, "FUEL TANKS SET THE CAPACITY", muted, 1.0f});
    labels_.push_back({{panelX, y + 16}, "EACH LITER WEIGHS 0.8 KG", muted, 1.0f});
    y += 42;

    labels_.push_back({{panelX, y}, "BOMBS BY PYLON", muted, 1.0f});
    y += 16;
    const auto& pylons = blueprint_->layout().pylons;
    if (pylons.empty())
        labels_.push_back({{panelX, y}, "ADD PYLONS IN PARTS", muted, 1.0f});
    constexpr float labelWidth = 24;
    constexpr float width = (panelWidth - labelWidth - 9) / bombPresets.size();
    for (std::size_t index = 0; index < pylons.size(); ++index, y += 25)
    {
        labels_.push_back({{panelX, y + 5}, format("%zu", index + 1), ink, 1.0f});
        for (std::size_t choice = 0; choice < bombPresets.size(); ++choice)
        {
            const auto type = static_cast<BombType>(choice);
            auto& button = addButton({{panelX + labelWidth + choice * (width + 3), y}, {width, 22}},
                                     std::string(bombPreset(type).name), [this, index, type] {
                if (blueprint_->layout().pylons.at(index).bomb == type) return;
                beginEdit();
                blueprint_->setPylonBomb(index, type);
                edited();
            });
            button.small = true;
            button.active = pylons[index].bomb == type;
        }
    }
}

void AircraftWorkshop::changeLoadout(const AircraftLoadout& loadout)
{
    if (blueprint_->layout().loadout == loadout) return;
    beginEdit();
    blueprint_->setLoadout(loadout);
    edited();
}
