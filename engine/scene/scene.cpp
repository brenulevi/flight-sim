#include "scene.h"

#include <stdexcept>
#include <utility>

Scene::Scene(float verticalFovRadians, float nearPlane, float farPlane)
    : camera_(verticalFovRadians, nearPlane, farPlane)
{
}

void Scene::addRenderSource(RenderSource source)
{
    if (!source) throw std::invalid_argument("Scene render source must be callable");
    renderSources_.push_back(std::move(source));
}

void Scene::addEffectPass(RenderPass pass)
{
    if (!pass) throw std::invalid_argument("Scene effect pass must be callable");
    effectPasses_.push_back(std::move(pass));
}

void Scene::addOverlayPass(RenderPass pass)
{
    if (!pass) throw std::invalid_argument("Scene overlay pass must be callable");
    overlayPasses_.push_back(std::move(pass));
}

void Scene::addUiLayer(UiLayer layer)
{
    if (!layer) throw std::invalid_argument("UI layer must be callable");
    uiLayers_.push_back(std::move(layer));
}
