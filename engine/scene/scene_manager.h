#pragma once

#include <exception>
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
    using LoadErrorHandler = std::function<void(const std::exception&)>;

    SceneManager();
    ~SceneManager();
    SceneManager(const SceneManager&) = delete;
    SceneManager& operator=(const SceneManager&) = delete;

    void registerScene(std::string name, Factory factory);
    // Requests are deferred; the last request in a frame wins. A load error
    // handler can keep the application running with the current scene.
    void requestScene(std::string_view name, LoadErrorHandler onLoadError = {});
    // The application calls this between frames, with its OpenGL context current.
    // Factory failure leaves the previous scene active. Requesting it again is a no-op.
    bool applyPendingChange();
    void clear() noexcept;

    Scene* active() { return active_.get(); }
    const Scene* active() const { return active_.get(); }
    std::string_view activeName() const { return activeName_; }

private:
    struct Request
    {
        std::string name;
        LoadErrorHandler onLoadError;
    };

    std::map<std::string, Factory, std::less<>> factories_;
    std::unique_ptr<Scene> active_;
    std::string activeName_;
    std::optional<Request> pending_;
};
