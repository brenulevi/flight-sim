#version 330 core
in vec3 worldPosition;

uniform vec3 lightPosition;
uniform float lightRange;

void main()
{
    gl_FragDepth = length(worldPosition - lightPosition) / lightRange;
}
