#include "ui_renderer.h"

#include <cstddef>
#include "rendering/vertex_buffer_layout.h"
#include "rendering/transparent_pass.h"

UiRenderer::UiRenderer()
    : shader_(Shader::fromFiles(ENGINE_SHADER_DIR "/ui.vert",ENGINE_SHADER_DIR "/ui.frag")),
      buffer_(nullptr,0,GL_STREAM_DRAW)
{
    array_.addVertexBuffer(buffer_,VertexBufferLayout(sizeof(UiVertex),{
        {0,2,GL_FLOAT,GL_FALSE,offsetof(UiVertex,position)},
        {1,4,GL_FLOAT,GL_FALSE,offsetof(UiVertex,color)},
    }));
}

void UiRenderer::draw(const UiCanvas& canvas)
{
    if (canvas.vertices().empty()) return;
    TransparentPass state(false);
    shader_.use();
    shader_.setMat4("viewProjection",canvas.camera().viewProjection());
    array_.bind(); buffer_.bind();
    glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(canvas.vertices().size_bytes()),canvas.vertices().data(),GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(canvas.vertices().size()));
}
