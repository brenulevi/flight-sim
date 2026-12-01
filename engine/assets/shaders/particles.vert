#version 330 core

layout(location = 0) in vec4 centerAndRadius;
layout(location = 1) in vec4 instanceColor;
layout(location = 2) in vec3 kindSeedAge;

uniform mat4 viewProjection;
uniform vec3 projectionScale;
uniform int voxelPass;

out vec2 spritePosition;
flat out vec4 color;
flat out vec2 particle;
flat out float voxelLight;

const vec2 corners[6] = vec2[6](
    vec2(-1.0, -1.0), vec2(1.0, -1.0), vec2(1.0, 1.0),
    vec2(-1.0, -1.0), vec2(1.0, 1.0), vec2(-1.0, 1.0)
);

void main()
{
    color = instanceColor;
    particle = kindSeedAge.xy;
    voxelLight = 1.0;
    if (voxelPass != 0)
    {
        int face = gl_VertexID / 6;
        int axis = face / 2;
        float sign = (face % 2 == 0) ? -1.0 : 1.0;
        vec2 corner = corners[gl_VertexID % 6];
        vec3 position = vec3(0.0), normal = vec3(0.0);
        position[axis] = sign;
        position[(axis + 1) % 3] = corner.x;
        position[(axis + 2) % 3] = corner.y * sign;
        normal[axis] = sign;
        float yaw = kindSeedAge.y + kindSeedAge.z * 2.0;
        float pitch = kindSeedAge.y * 0.7 + kindSeedAge.z * 1.1;
        float c = cos(yaw), s = sin(yaw), a = cos(pitch), b = sin(pitch);
        mat3 rotation = mat3(c,0,-s, 0,1,0, s,0,c) * mat3(1,0,0, 0,a,b, 0,-b,a);
        voxelLight = 0.48 + 0.52 * max(0.0,dot(rotation * normal, normalize(vec3(0.4,0.8,0.3))));
        spritePosition = vec2(0.0);
        gl_Position = viewProjection * vec4(centerAndRadius.xyz + rotation * position * centerAndRadius.w, 1.0);
    }
    else
    {
        spritePosition = corners[gl_VertexID];
        gl_Position = viewProjection * vec4(centerAndRadius.xyz, 1.0);
        gl_Position.xy += spritePosition * centerAndRadius.w * projectionScale.xy;
    }
}
