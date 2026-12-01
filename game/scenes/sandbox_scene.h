#pragma once

#include "scene/scene.h"

class SandboxScene final : public Scene
{
public:
    SandboxScene();

    void update(const SceneUpdate& frame) override;
    std::string status() const override { return "MineFlight | Material and lighting sandbox | F2 Fly"; }

private:
    entt::entity cube_ = entt::null;
};
