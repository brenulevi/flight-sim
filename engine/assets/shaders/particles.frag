#version 330 core

in vec2 spritePosition;
flat in vec4 color;
flat in vec2 particle;
flat in float voxelLight;
out vec4 fragment;

float randomValue(vec2 cell)
{
    return fract(sin(dot(cell, vec2(12.9898, 78.233))) * 43758.5453);
}

float noise(vec2 p)
{
    vec2 cell = floor(p);
    vec2 blend = smoothstep(vec2(0.0), vec2(1.0), fract(p));
    return mix(mix(randomValue(cell), randomValue(cell + vec2(1.0, 0.0)), blend.x),
               mix(randomValue(cell + vec2(0.0, 1.0)), randomValue(cell + vec2(1.0, 1.0)), blend.x), blend.y);
}

void main()
{
    float radius = length(spritePosition);
    float alpha;
    float light;
    if (particle.x > 2.5)
    {
        alpha = 1.0;
        light = voxelLight;
    }
    else if (particle.x > 1.5)
    {
        alpha = 1.0 - smoothstep(0.8,1.0,radius);
        light = 1.0;
    }
    else if (particle.x > 0.5)
    {
        vec2 p = spritePosition * 2.4 + vec2(particle.y, particle.y * 0.37);
        float density = 0.68 * noise(p) + 0.32 * noise(2.8 * p);
        alpha = (1.0 - smoothstep(0.0, 1.0, radius + 0.21 * (1.0 - density))) * (0.38 + 0.62 * density);
        light = 0.86 + 0.22 * density + 0.16 * spritePosition.y;
    }
    else
    {
        float angle = atan(spritePosition.y, spritePosition.x + 0.0001);
        float edge = 0.76 + 0.10 * cos(5.0 * angle + particle.y) + 0.07 * sin(3.0 * angle + particle.y);
        alpha = 1.0 - smoothstep(edge - 0.13, edge, radius);
        light = 0.72 + 0.28 * spritePosition.y + 0.18 * cos(3.0 * spritePosition.x + particle.y);
    }
    fragment = vec4(color.rgb * light, color.a * alpha);
}
