#pragma once

#include "rendering/material.h"
#include "rendering/mesh.h"
#include "rendering/perspective_camera.h"
#include "rendering/shader.h"

class Renderer;

class SandboxScene
{
public:
    SandboxScene();

    void submit(Renderer& renderer, int width, int height, float elapsedSeconds);

private:
    Shader shader_;
    Mesh cube_;
    Mesh floor_;
    Material cubeMaterial_;
    Material floorMaterial_;
    PerspectiveCamera camera_;
};
