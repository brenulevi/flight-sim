#include "renderer.h"

#include <array>
#include <cmath>
#include <numbers>
#include <algorithm>
#include <glm/gtc/matrix_access.hpp>
#include <stdexcept>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/geometric.hpp>
#include <glm/vector_relational.hpp>

#include "material.h"
#include "mesh.h"
#include "shader.h"
#include "shadow_map.h"
#include "texture_cube.h"
#include "vertex_array.h"
#include "scene/environment.h"
#include "particles/particle_renderer.h"
#include "ui/ui_renderer.h"
#include "ecs/components.h"
#include <entt/entity/registry.hpp>

namespace
{
    constexpr int directionalShadowUnit = 2;
    constexpr int spotShadowUnit = 3;
    constexpr int pointShadowUnit = 4;
    constexpr float shadowNear = 0.1f;

    void optional(Shader& shader, const char* name, int value)
    { if (shader.hasUniform(name)) shader.setInt(name, value); }
    void optional(Shader& shader, const char* name, float value)
    { if (shader.hasUniform(name)) shader.setFloat(name, value); }
    void optional(Shader& shader, const char* name, const glm::vec3& value)
    { if (shader.hasUniform(name)) shader.setVec3(name, value); }
    void optional(Shader& shader, const char* name, const glm::mat4& value)
    { if (shader.hasUniform(name)) shader.setMat4(name, value); }

    void applySkyGradient(Shader& shader, const SkySettings& sky, const glm::vec3& towardSun)
    {
        const bool gradientEnabled = sky.gradient.has_value() && !sky.skybox;
        optional(shader, "skyGradientEnabled", static_cast<int>(gradientEnabled));
        if (!gradientEnabled) return;
        optional(shader, "skyHorizonColor", sky.color);
        optional(shader, "skyZenithColor", sky.gradient->zenithColor);
        optional(shader, "skySunGlow", sky.gradient->sunGlow);
        optional(shader, "skySunDirection", towardSun);
        optional(shader, "skyIntensity", sky.intensity);
    }

    glm::mat4 lightView(const glm::vec3& position, const glm::vec3& direction)
    {
        const glm::vec3 up = std::abs(direction.y) > 0.99f ? glm::vec3(0, 0, 1) : glm::vec3(0, 1, 0);
        return glm::lookAtRH(position, position + direction, up);
    }

    constexpr std::array<glm::vec3, 6> cubeDirections{{
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
    }};
    constexpr std::array<glm::vec3, 6> cubeUpVectors{{
        {0, -1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {0, -1, 0}, {0, -1, 0},
    }};
}

struct Renderer::ShadowResources
{
    struct Caster
    {
        std::uint64_t mesh;
        glm::mat4 model;
        std::optional<RenderBounds> bounds;
        bool operator==(const Caster&) const = default;
    };
    std::unique_ptr<ShadowMap> directional;
    std::unique_ptr<ShadowMap> spot;
    std::unique_ptr<ShadowMap> point;
    int directionalResolution = 0;
    bool directionalEnabled = false, spotEnabled = false, pointEnabled = false;
    glm::mat4 directionalMatrix{0}, spotMatrix{0}, pointProjection{0};
    glm::vec3 pointPosition{0};
    float offsetFactor = 0, offsetUnits = 0;
    std::vector<Caster> casters;
    Shader planarShader = Shader::fromFiles(ENGINE_SHADER_DIR "/shadow.vert", ENGINE_SHADER_DIR "/shadow.frag");
    Shader pointShader = Shader::fromFiles(ENGINE_SHADER_DIR "/shadow.vert", ENGINE_SHADER_DIR "/point_shadow.frag");
};

struct Renderer::WireframeResources
{
    Shader shader = Shader::fromFiles(ENGINE_SHADER_DIR "/wireframe.vert", ENGINE_SHADER_DIR "/wireframe.frag",
                                      ENGINE_SHADER_DIR "/atmosphere.glsl");
};

struct Renderer::SkyResources
{
    Shader shader = Shader::fromFiles(ENGINE_SHADER_DIR "/skybox.vert", ENGINE_SHADER_DIR "/skybox.frag",
                                      ENGINE_SHADER_DIR "/atmosphere.glsl");
    VertexArray array;
};

Renderer::Renderer()
{
    if(!gladLoadGL(glfwGetProcAddress))
    {
        throw std::runtime_error("Could not load OpenGL functions");
    }
}

Renderer::~Renderer()
{
}

void Renderer::renderParticles(const entt::registry& entities, const RenderView& view)
{
    if (entities.view<const ParticleEmitter>().empty()) return;
    if (!particles_) particles_ = std::make_unique<ParticleRenderer>();
    particles_->draw(entities,view);
}

void Renderer::renderUi(const UiCanvas& canvas)
{
    if (canvas.vertices().empty()) return;
    if (!ui_) ui_ = std::make_unique<UiRenderer>();
    ui_->draw(canvas);
}

void Renderer::clear()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void Renderer::beginFrame(int width, int height, const glm::vec3& clearColor)
{
    glViewport(0, 0, width, height);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glClearColor(clearColor.r, clearColor.g, clearColor.b, 1.0f);
    clear();
}

void Renderer::beginScene(const SceneEnvironment& environment, const SceneView& view, const glm::vec3& towardSun)
{
    environment.validate();
    beginFrame(view.width, view.height, environment.sky.color);
    const bool useSkybox = static_cast<bool>(environment.sky.skybox);
    if (!useSkybox && !environment.sky.gradient) return;
    if (!sky_) sky_ = std::make_unique<SkyResources>();

    GLint program = 0, array = 0, activeTexture = 0, cubeTexture = 0;
    glGetIntegerv(GL_CURRENT_PROGRAM, &program);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &array);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &activeTexture);
    const auto culling = glIsEnabled(GL_CULL_FACE);
    const auto blending = glIsEnabled(GL_BLEND);
    GLboolean seamless = GL_FALSE;
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    sky_->shader.use();
    // Camera rotation affects the sky; camera translation does not.
    sky_->shader.setMat4("inverseViewProjection", glm::inverse(view.projection * glm::mat4(glm::mat3(view.view))));
    sky_->shader.setInt("useSkybox", useSkybox);
    applySkyGradient(sky_->shader, environment.sky, towardSun);
    if (useSkybox)
    {
        glActiveTexture(GL_TEXTURE0);
        glGetIntegerv(GL_TEXTURE_BINDING_CUBE_MAP, &cubeTexture);
        seamless = glIsEnabled(GL_TEXTURE_CUBE_MAP_SEAMLESS);
        glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
        sky_->shader.setInt("skybox", 0);
        sky_->shader.setFloat("rotationRadians", environment.sky.rotationRadians);
        sky_->shader.setFloat("intensity", environment.sky.intensity);
        environment.sky.skybox->bind(0);
    }
    sky_->array.bind();
    glDrawArrays(GL_TRIANGLES, 0, 3);
    if (useSkybox)
    {
        glBindTexture(GL_TEXTURE_CUBE_MAP, static_cast<GLuint>(cubeTexture));
        glActiveTexture(static_cast<GLenum>(activeTexture));
        if (!seamless) glDisable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
    }
    glBindVertexArray(static_cast<GLuint>(array));
    glUseProgram(static_cast<GLuint>(program));
    if (culling) glEnable(GL_CULL_FACE);
    if (blending) glEnable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
}

namespace
{
    bool visible(const RenderItem& item, const glm::mat4& matrix)
    {
        if (!item.bounds) return true;
        const auto x = glm::row(matrix, 0), y = glm::row(matrix, 1);
        const auto z = glm::row(matrix, 2), w = glm::row(matrix, 3);
        for (const auto& plane : std::array{w + x, w - x, w + y, w - y, w + z, w - z})
        {
            const auto& bounds = *item.bounds;
            const glm::vec3 corner{plane.x >= 0 ? bounds.maximum.x : bounds.minimum.x,
                                   plane.y >= 0 ? bounds.maximum.y : bounds.minimum.y,
                                   plane.z >= 0 ? bounds.maximum.z : bounds.minimum.z};
            if (glm::dot(plane, glm::vec4(corner, 1)) < 0) return false;
        }
        return true;
    }

    glm::mat4 directionalMatrix(const DirectionalLight& light)
    {
        const float extent = light.shadowExtent;
        const float depth = light.shadows.depthExtent > 0 ? light.shadows.depthExtent : extent;
        const auto view = lightView(-light.direction * depth * 2.0f, light.direction);
        glm::vec3 center(view * glm::vec4(light.shadowCenter, 1));
        const float step = light.shadows.snapTexels * (2 * extent / light.shadows.resolution);
        if (step > 0) center = glm::round(center / step) * step;
        return glm::orthoRH_NO(center.x - extent, center.x + extent, center.y - extent, center.y + extent,
                              -center.z - depth, -center.z + depth) * view;
    }

    bool enabled(const glm::vec3& color) { return glm::any(glm::greaterThan(color, glm::vec3{0})); }
}

void Renderer::applyEnvironment(Shader& shader, const SceneEnvironment& environment, const glm::vec3& towardSun) const
{
    optional(shader, "ambientLight", environment.ambientLight);
    optional(shader, "fogEnabled", static_cast<int>(environment.fog.enabled));
    optional(shader, "fogColor", environment.fog.color);
    optional(shader, "fogStart", environment.fog.start);
    optional(shader, "fogEnd", environment.fog.end);
    optional(shader, "fogHeightDensity", environment.fog.height ? environment.fog.height->density : 0.0f);
    if (environment.fog.height)
    {
        optional(shader, "fogBaseHeight", environment.fog.height->baseHeight);
        optional(shader, "fogScaleHeight", environment.fog.height->scaleHeight);
    }
    applySkyGradient(shader, environment.sky, towardSun);
}

void Renderer::draw(const Mesh& mesh) const
{
    mesh.bind();
    glDrawElements(GL_TRIANGLES, mesh.indexCount(), GL_UNSIGNED_INT, nullptr);
}

void Renderer::drawShadowCasters(Shader& shader, std::span<const RenderItem> objects,
                                const glm::mat4& matrix) const
{
    shader.setMat4("lightViewProjection", matrix);
    for (const auto& item : objects)
    {
        if (!item.castsShadow || !visible(item, matrix)) continue;
        shader.setMat4("model", item.model);
        draw(item.mesh);
    }
}

void Renderer::renderScene(std::span<const RenderItem> objects, const SceneLighting& lights,
                           const SceneEnvironment& environment, const SceneView& view)
{
    environment.validate();
    const auto& directional = lights.directional;
    const auto& spot = lights.spot;
    const auto& point = lights.point;
    const auto directionalVP = directionalMatrix(directional);
    const auto spotVP = glm::perspectiveRH_NO(spot.outerAngleRadians * 2, 1.0f, shadowNear, spot.range) *
                        lightView(spot.position, glm::normalize(spot.direction));
    const auto pointProjection = glm::perspectiveRH_NO(std::numbers::pi_v<float> * 0.5f, 1.0f, shadowNear, point.range);
    if (!shadows_) shadows_ = std::make_unique<ShadowResources>();
    auto& shadows = *shadows_;
    std::vector<ShadowResources::Caster> casters;
    for (const auto& item : objects) if (item.castsShadow) casters.push_back({item.mesh.id(), item.model, item.bounds});
    const bool changed = casters != shadows.casters;
    const bool directionalOn = enabled(directional.color), spotOn = enabled(spot.color), pointOn = enabled(point.color);
    bool newDirectional = false;
    if (directionalOn && shadows.directionalResolution != directional.shadows.resolution)
    {
        shadows.directional = std::make_unique<ShadowMap>(ShadowMap::Type::Planar, directional.shadows.resolution);
        shadows.directionalResolution = directional.shadows.resolution;
        newDirectional = true;
    }
    if (spotOn && !shadows.spot) shadows.spot = std::make_unique<ShadowMap>(ShadowMap::Type::Planar, 1024);
    if (pointOn && !shadows.point) shadows.point = std::make_unique<ShadowMap>(ShadowMap::Type::Cube, 512);

    GLint framebuffer = 0;
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &framebuffer);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    try
    {
        shadows.planarShader.use();
        glEnable(GL_POLYGON_OFFSET_FILL);
        if (directionalOn && (changed || newDirectional || !shadows.directionalEnabled || directionalVP != shadows.directionalMatrix ||
            directional.shadows.offsetFactor != shadows.offsetFactor || directional.shadows.offsetUnits != shadows.offsetUnits))
        {
            glPolygonOffset(directional.shadows.offsetFactor, directional.shadows.offsetUnits);
            shadows.directional->beginPass();
            drawShadowCasters(shadows.planarShader, objects, directionalVP);
        }
        if (spotOn && (changed || !shadows.spotEnabled || spotVP != shadows.spotMatrix))
        {
            glPolygonOffset(3, 4);
            shadows.spot->beginPass();
            drawShadowCasters(shadows.planarShader, objects, spotVP);
        }
        glDisable(GL_POLYGON_OFFSET_FILL);
        if (pointOn && (changed || !shadows.pointEnabled || pointProjection != shadows.pointProjection || point.position != shadows.pointPosition))
        {
            shadows.pointShader.use();
            shadows.pointShader.setVec3("lightPosition", point.position);
            shadows.pointShader.setFloat("lightRange", point.range);
            for (GLuint face = 0; face < cubeDirections.size(); ++face)
            {
                const auto faceView = glm::lookAtRH(point.position, point.position + cubeDirections[face], cubeUpVectors[face]);
                shadows.point->beginPass(face);
                drawShadowCasters(shadows.pointShader, objects, pointProjection * faceView);
            }
        }
    }
    catch (...)
    {
        glDisable(GL_POLYGON_OFFSET_FILL);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(framebuffer));
        throw;
    }
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(framebuffer));
    shadows.casters = std::move(casters);
    shadows.directionalMatrix = directionalVP;
    shadows.spotMatrix = spotVP;
    shadows.pointProjection = pointProjection;
    shadows.pointPosition = point.position;
    shadows.directionalEnabled = directionalOn;
    shadows.spotEnabled = spotOn;
    shadows.pointEnabled = pointOn;
    shadows.offsetFactor = directional.shadows.offsetFactor;
    shadows.offsetUnits = directional.shadows.offsetUnits;

    const auto towardSun = -glm::normalize(directional.direction);
    beginScene(environment, view, towardSun);
    if (shadows.directional) shadows.directional->bind(directionalShadowUnit);
    if (shadows.spot) shadows.spot->bind(spotShadowUnit);
    if (shadows.point) shadows.point->bind(pointShadowUnit);
    const auto viewProjection = view.projection * view.view;
    const Material* previous = nullptr;
    for (const auto& item : objects)
    {
        if (!visible(item, viewProjection)) continue;
        auto& shader = item.material.shader();
        if (previous != &item.material)
        {
            item.material.bind();
            optional(shader, "directionalShadowMap", directionalShadowUnit);
            optional(shader, "spotShadowMap", spotShadowUnit);
            optional(shader, "pointShadowMap", pointShadowUnit);
            optional(shader, "viewProjection", viewProjection);
            optional(shader, "directionalViewProjection", directionalVP);
            optional(shader, "spotViewProjection", spotVP);
            optional(shader, "cameraPosition", view.cameraPosition);
            applyEnvironment(shader, environment, towardSun);
            optional(shader, "directionalLight.direction", -towardSun);
            optional(shader, "directionalLight.color", directional.color);
            optional(shader, "spotLight.position", spot.position);
            optional(shader, "spotLight.direction", glm::normalize(spot.direction));
            optional(shader, "spotLight.color", spot.color);
            optional(shader, "spotLight.innerCos", std::cos(spot.innerAngleRadians));
            optional(shader, "spotLight.outerCos", std::cos(spot.outerAngleRadians));
            optional(shader, "spotLight.range", spot.range);
            optional(shader, "pointLight.position", point.position);
            optional(shader, "pointLight.color", point.color);
            optional(shader, "pointLight.range", point.range);
            previous = &item.material;
        }
        shader.setMat4("model", item.model);
        draw(item.mesh);
    }

    if (std::ranges::any_of(objects, [](const auto& item) { return item.wireframe.has_value(); }))
    {
        if (!wireframe_) wireframe_ = std::make_unique<WireframeResources>();
        auto& shader = wireframe_->shader;
        shader.use();
        shader.setMat4("viewProjection", viewProjection);
        shader.setVec3("cameraPosition", view.cameraPosition);
        applyEnvironment(shader, environment, towardSun);
        glDepthMask(GL_FALSE);
        glEnable(GL_POLYGON_OFFSET_LINE);
        glPolygonOffset(-1, -1);
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        for (const auto& item : objects)
        {
            if (!item.wireframe || !visible(item, viewProjection)) continue;
            shader.setMat4("model", item.model);
            shader.setFloat("gridSize", item.wireframe->gridSize);
            shader.setVec3("lineColor", item.wireframe->color);
            shader.setVec3("gridColor", item.wireframe->gridColor);
            draw(item.mesh);
        }
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        glDisable(GL_POLYGON_OFFSET_LINE);
        glDepthMask(GL_TRUE);
    }
}
