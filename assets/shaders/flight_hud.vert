#version 330 core

layout(location = 0) in vec2 position;
layout(location = 1) in vec4 vertexColor;

uniform vec3 canvasSize;
out vec4 hudColor;

void main()
{
    vec2 screen = position / canvasSize.xy;
    gl_Position = vec4(screen.x * 2.0 - 1.0, 1.0 - screen.y * 2.0, 0.0, 1.0);
    hudColor = vertexColor;
}
