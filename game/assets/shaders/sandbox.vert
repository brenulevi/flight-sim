#version 330 core
layout (location = 0) in vec3 position;
layout (location = 1) in vec3 normal;
layout (location = 2) in vec2 textureCoordinates;

uniform mat4 model;
uniform mat4 viewProjection;
uniform mat4 directionalViewProjection;
uniform mat4 spotViewProjection;

out vec3 worldPosition;
out vec3 worldNormal;
out vec2 uv;
out vec4 directionalShadowPosition;
out vec4 spotShadowPosition;

void main()
{
    vec4 worldVertex = model * vec4(position, 1.0);
    worldPosition = worldVertex.xyz;
    worldNormal = transpose(inverse(mat3(model))) * normal;
    uv = textureCoordinates;
    directionalShadowPosition = directionalViewProjection * worldVertex;
    spotShadowPosition = spotViewProjection * worldVertex;
    gl_Position = viewProjection * worldVertex;
}
