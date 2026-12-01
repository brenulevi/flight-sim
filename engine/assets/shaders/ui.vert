#version 330 core
layout(location=0) in vec2 position;
layout(location=1) in vec4 vertexColor;
uniform mat4 viewProjection;
out vec4 uiColor;
void main() { gl_Position = viewProjection * vec4(position,0,1); uiColor = vertexColor; }
