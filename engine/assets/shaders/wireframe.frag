#version 330 core
in vec3 worldPosition;
uniform float gridSize;
uniform vec3 lineColor;
uniform vec3 gridColor;
uniform vec3 cameraPosition;
out vec4 fragmentColor;
vec3 applyAtmosphericFog(vec3 color, vec3 eye, vec3 surface);
void main()
{
    vec3 color = lineColor;
    if (gridSize > 0.0)
    {
        vec2 edge = abs(worldPosition.xz - round(worldPosition.xz / gridSize) * gridSize);
        if (min(edge.x, edge.y) < 0.02) color = gridColor;
    }
    fragmentColor = vec4(applyAtmosphericFog(color, cameraPosition, worldPosition), 1.0);
}
