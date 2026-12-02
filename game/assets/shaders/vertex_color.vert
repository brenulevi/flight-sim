#version 330 core

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 color;

uniform mat4 viewProjection;
uniform mat4 directionalViewProjection;
uniform mat4 model;
struct DirectionalLight { vec3 direction; vec3 color; };
uniform DirectionalLight directionalLight;

out vec3 worldPosition;
out vec3 surfaceColor;
out vec4 lightPosition;
out float sunFacing;
flat out float upFacing;

void main()
{
    vec4 transformed = model * vec4(position, 1.0);
    worldPosition = transformed.xyz;
    surfaceColor = color;
    lightPosition = directionalViewProjection * transformed;
    vec3 worldNormal = normalize(transpose(inverse(mat3(model))) * normal);
    sunFacing = max(dot(worldNormal, -directionalLight.direction), 0.0);
    upFacing = worldNormal.y;
    gl_Position = viewProjection * transformed;
}
