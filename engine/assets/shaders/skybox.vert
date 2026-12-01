#version 330 core

out vec2 screenPosition;

void main()
{
    vec2 corner = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    screenPosition = corner * 2.0 - 1.0;
    gl_Position = vec4(screenPosition, 1.0, 1.0);
}
