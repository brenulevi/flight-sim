#version 330 core
in vec3 worldPosition;
uniform float gridSize;
uniform vec3 lineColor;
uniform vec3 gridColor;
uniform vec3 cameraPosition;
uniform bool fogEnabled;
uniform vec3 fogColor;
uniform float fogStart;
uniform float fogEnd;
out vec4 fragmentColor;
void main()
{
    vec3 color = lineColor;
    if (gridSize > 0.0)
    {
        vec2 edge = abs(worldPosition.xz - round(worldPosition.xz / gridSize) * gridSize);
        if (min(edge.x, edge.y) < 0.02) color = gridColor;
    }
    float fog = fogEnabled ? smoothstep(fogStart, fogEnd, length(worldPosition.xz - cameraPosition.xz)) : 0.0;
    fragmentColor = vec4(mix(color, fogColor, fog), 1.0);
}
