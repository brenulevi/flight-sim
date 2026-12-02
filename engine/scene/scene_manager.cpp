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

void SceneManager::requestScene(std::string_view name, LoadErrorHandler onLoadError)
{
    if (!factories_.contains(name)) throw std::invalid_argument("Unknown scene: " + std::string(name));
    pending_ = Request{std::string(name), std::move(onLoadError)};
}

bool SceneManager::applyPendingChange()
{
    auto requested = std::exchange(pending_, std::nullopt);
    if (!requested || requested->name == activeName_) return false;
    std::unique_ptr<Scene> next;
    try
    {
        next = factories_.at(requested->name)();
        if (!next) throw std::runtime_error("Scene factory returned null: " + requested->name);
    }
    catch (const std::exception& error)
    {
        if (!requested->onLoadError) throw;
        requested->onLoadError(error);
        return false;
    }

    if (active_) active_->onExit();
    active_ = std::move(next);
    activeName_ = std::move(requested->name);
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
