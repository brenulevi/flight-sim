#include "scene_manager.h"

#include <stdexcept>
#include <utility>

#include "scene.h"

SceneManager::SceneManager() = default;
SceneManager::~SceneManager() { clear(); }

void SceneManager::registerScene(std::string name, Factory factory)
{
    if (name.empty() || !factory) throw std::invalid_argument("Scene registration needs a name and factory");
    if (!factories_.try_emplace(std::move(name), std::move(factory)).second)
    {
        throw std::invalid_argument("Scene name is already registered");
    }
}

void SceneManager::requestScene(std::string_view name)
{
    if (!factories_.contains(name)) throw std::invalid_argument("Unknown scene: " + std::string(name));
    pending_ = name;
}

bool SceneManager::applyPendingChange()
{
    auto requested = std::exchange(pending_, std::nullopt);
    if (!requested || *requested == activeName_) return false;
    auto next = factories_.at(*requested)();
    if (!next) throw std::runtime_error("Scene factory returned null: " + *requested);

    if (active_) active_->onExit();
    active_ = std::move(next);
    activeName_ = std::move(*requested);
    active_->onEnter();
    return true;
}

void SceneManager::clear() noexcept
{
    if (active_) active_->onExit();
    active_.reset();
    activeName_.clear();
    pending_.reset();
}
