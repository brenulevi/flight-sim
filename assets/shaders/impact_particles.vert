#version 330 core

layout(location = 0) in vec4 centerAndRadius;
layout(location = 1) in vec4 instanceColor;
layout(location = 2) in vec2 kindAndSeed;

uniform mat4 viewProjection;
uniform vec3 projectionScale;

out vec2 spritePosition;
flat out vec4 color;
flat out vec2 particle;

const vec2 corners[6] = vec2[6](
    vec2(-1.0, -1.0), vec2(1.0, -1.0), vec2(1.0, 1.0),
    vec2(-1.0, -1.0), vec2(1.0, 1.0), vec2(-1.0, 1.0)
);

void main()
{
    spritePosition = corners[gl_VertexID];
    color = instanceColor;
    particle = kindAndSeed;
    gl_Position = viewProjection * vec4(centerAndRadius.xyz, 1.0);
    gl_Position.xy += spritePosition * centerAndRadius.w * projectionScale.xy;
}
