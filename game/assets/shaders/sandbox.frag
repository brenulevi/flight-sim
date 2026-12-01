#version 330 core
in vec3 worldPosition;
in vec3 worldNormal;
in vec2 uv;
in vec4 directionalShadowPosition;
in vec4 spotShadowPosition;

struct DirectionalLight
{
    vec3 direction;
    vec3 color;
};

struct SpotLight
{
    vec3 position;
    vec3 direction;
    vec3 color;
    float innerCos;
    float outerCos;
    float range;
};

struct PointLight
{
    vec3 position;
    vec3 color;
    float range;
};

uniform sampler2D diffuseMap;
uniform sampler2D specularMap;
uniform sampler2D directionalShadowMap;
uniform sampler2D spotShadowMap;
uniform samplerCube pointShadowMap;
uniform vec3 cameraPosition;
uniform vec3 ambientLight;
uniform vec3 materialTint;
uniform bool fogEnabled;
uniform vec3 fogColor;
uniform float fogStart;
uniform float fogEnd;
uniform DirectionalLight directionalLight;
uniform SpotLight spotLight;
uniform PointLight pointLight;

out vec4 fragmentColor;

float planarVisibility(sampler2D shadowMap, vec4 lightPosition, float lambert)
{
    if (lightPosition.w <= 0.0)
        return 1.0;
    vec3 projected = (lightPosition.xyz / lightPosition.w) * 0.5 + 0.5;
    if (any(lessThan(projected, vec3(0.0))) || any(greaterThan(projected, vec3(1.0))))
        return 1.0;

    float bias = max(0.00065 * (1.0 - lambert), 0.00015);
    vec2 texel = 1.0 / vec2(textureSize(shadowMap, 0));
    float visible = 0.0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x)
        {
            float depth = texture(shadowMap, projected.xy + vec2(x, y) * texel).r;
            visible += projected.z - bias <= depth ? 1.0 : 0.0;
        }
    return visible / 9.0;
}

float pointVisibility(vec3 lightToSurface, float distanceToLight, float lambert)
{
    const vec3 offsets[7] = vec3[7](vec3(0), vec3(1, 0, 0), vec3(-1, 0, 0),
                                    vec3(0, 1, 0), vec3(0, -1, 0), vec3(0, 0, 1), vec3(0, 0, -1));
    vec3 direction = lightToSurface / distanceToLight;
    float filterRadius = 2.0 / float(textureSize(pointShadowMap, 0).x);
    float bias = max(0.025 * (1.0 - lambert), 0.008);
    float visible = 0.0;
    for (int i = 0; i < offsets.length(); ++i)
    {
        float depth = texture(pointShadowMap, direction + offsets[i] * filterRadius).r * pointLight.range;
        visible += distanceToLight - bias <= depth ? 1.0 : 0.0;
    }
    return visible / float(offsets.length());
}

float attenuation(float distanceToLight, float range)
{
    float fade = 1.0 - smoothstep(range * 0.65, range, distanceToLight);
    return fade / (1.0 + 0.12 * distanceToLight + 0.1 * distanceToLight * distanceToLight);
}

vec3 shade(vec3 albedo, vec3 specular, vec3 normal, vec3 viewDirection, vec3 lightDirection, float lambert)
{
    vec3 halfway = normalize(lightDirection + viewDirection);
    float highlight = pow(max(dot(normal, halfway), 0.0), 24.0);
    return albedo * lambert + specular * highlight;
}

void main()
{
    vec3 normal = normalize(worldNormal);
    vec3 viewDirection = normalize(cameraPosition - worldPosition);
    vec3 albedo = texture(diffuseMap, uv).rgb * materialTint;
    vec3 specular = texture(specularMap, uv).rgb;
    vec3 lighting = albedo * ambientLight;

    vec3 lightDirection = -directionalLight.direction;
    float lambert = dot(normal, lightDirection);
    if (lambert > 0.0)
    {
        lighting += directionalLight.color * planarVisibility(directionalShadowMap, directionalShadowPosition, lambert)
                  * shade(albedo, specular, normal, viewDirection, lightDirection, lambert);
    }

    vec3 toSpot = spotLight.position - worldPosition;
    float spotDistance = length(toSpot);
    lightDirection = toSpot / max(spotDistance, 0.0001);
    lambert = dot(normal, lightDirection);
    float cone = smoothstep(spotLight.outerCos, spotLight.innerCos, dot(-lightDirection, spotLight.direction));
    if (lambert > 0.0 && cone > 0.0 && spotDistance < spotLight.range)
    {
        lighting += spotLight.color * cone * attenuation(spotDistance, spotLight.range)
                  * planarVisibility(spotShadowMap, spotShadowPosition, lambert)
                  * shade(albedo, specular, normal, viewDirection, lightDirection, lambert);
    }

    vec3 toPoint = pointLight.position - worldPosition;
    float pointDistance = length(toPoint);
    lightDirection = toPoint / max(pointDistance, 0.0001);
    lambert = dot(normal, lightDirection);
    if (lambert > 0.0 && pointDistance < pointLight.range)
    {
        lighting += pointLight.color * attenuation(pointDistance, pointLight.range)
                  * pointVisibility(-toPoint, pointDistance, lambert)
                  * shade(albedo, specular, normal, viewDirection, lightDirection, lambert);
    }

    float distanceToCamera = length(worldPosition.xz - cameraPosition.xz);
    float fog = fogEnabled ? smoothstep(fogStart, fogEnd, distanceToCamera) : 0.0;
    fragmentColor = vec4(mix(lighting, fogColor, fog), 1.0);
}
