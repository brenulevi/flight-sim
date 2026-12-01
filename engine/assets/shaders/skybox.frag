#version 330 core

in vec2 screenPosition;
uniform samplerCube skybox;
uniform mat4 inverseViewProjection;
uniform float rotationRadians;
uniform float intensity;
out vec4 fragmentColor;

void main()
{
    vec4 ray = inverseViewProjection * vec4(screenPosition, 1.0, 1.0);
    vec3 direction = ray.xyz / ray.w;
    float c = cos(rotationRadians);
    float s = sin(rotationRadians);
    direction = vec3(c * direction.x - s * direction.z, direction.y,
                     s * direction.x + c * direction.z);
    fragmentColor = vec4(texture(skybox, direction).rgb * intensity, 1.0);
}
