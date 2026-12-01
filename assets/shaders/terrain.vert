#version 330 core

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 color;

uniform mat4 viewProjection;
uniform mat4 lightViewProjection;
uniform mat4 model;
uniform vec3 sunDirection;

out vec3 worldPosition;
out vec3 surfaceColor;
out vec4 lightPosition;
out float sunFacing;

void main()
{
    vec4 transformed = model * vec4(position, 1.0);
    worldPosition = transformed.xyz;
    surfaceColor = color;
    lightPosition = lightViewProjection * transformed;
    sunFacing = max(dot(mat3(model) * normal, sunDirection), 0.0);
    gl_Position = viewProjection * transformed;
}
