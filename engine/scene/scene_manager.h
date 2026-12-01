#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

class Scene;

class SceneManager
{
public:
    using Factory = std::function<std::unique_ptr<Scene>()>;

    SceneManager();
    ~SceneManager();
    SceneManager(const SceneManager&) = delete;
    SceneManager& operator=(const SceneManager&) = delete;

    void registerScene(std::string name, Factory factory);
    // Requests are deferred; the last request in a frame wins.
    void requestScene(std::string_view name);
    // The application calls this between frames, with its OpenGL context current.
    // Factory failure leaves the previous scene active. Requesting it again is a no-op.
    bool applyPendingChange();
    void clear() noexcept;

    Scene* active() { return active_.get(); }
    const Scene* active() const { return active_.get(); }
    std::string_view activeName() const { return activeName_; }

private:
    std::map<std::string, Factory, std::less<>> factories_;
    std::unique_ptr<Scene> active_;
    std::string activeName_;
    std::optional<std::string> pending_;
};
