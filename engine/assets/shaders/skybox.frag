#version 330 core

in vec2 screenPosition;
uniform bool useSkybox;
uniform samplerCube skybox;
uniform mat4 inverseViewProjection;
uniform float rotationRadians;
uniform float intensity;
out vec4 fragmentColor;
vec3 gradientSkyColor(vec3 direction);

void main()
{
    vec4 ray = inverseViewProjection * vec4(screenPosition, 1.0, 1.0);
    vec3 direction = ray.xyz / ray.w;
    if (!useSkybox)
    {
        fragmentColor = vec4(gradientSkyColor(normalize(direction)), 1.0);
        return;
    }
    float c = cos(rotationRadians);
    float s = sin(rotationRadians);
    direction = vec3(c * direction.x - s * direction.z, direction.y,
                     s * direction.x + c * direction.z);
    fragmentColor = vec4(texture(skybox, direction).rgb * intensity, 1.0);
}
