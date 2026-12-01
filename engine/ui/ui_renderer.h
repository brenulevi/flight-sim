#pragma once

#include "ui_canvas.h"
#include "rendering/shader.h"
#include "rendering/vertex_buffer.h"
#include "rendering/vertex_array.h"

class UiRenderer
{
public:
    UiRenderer();
    UiCanvas& canvas() { return canvas_; }
    void draw(const UiCanvas& canvas);

private:
    UiCanvas canvas_;
    Shader shader_;
    VertexBuffer buffer_;
    VertexArray array_;
};
