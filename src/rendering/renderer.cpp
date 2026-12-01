#include "renderer.h"

#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/geometric.hpp>

#include "material.h"
#include "mesh.h"
#include "shader.h"
#include "shadow_map.h"

namespace
{
    constexpr int directionalShadowUnit = 2;
    constexpr int spotShadowUnit = 3;
    constexpr int pointShadowUnit = 4;
    constexpr float shadowNear = 0.1f;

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
    ShadowMap directional{ShadowMap::Type::Planar, 1024};
    ShadowMap spot{ShadowMap::Type::Planar, 1024};
    ShadowMap point{ShadowMap::Type::Cube, 512};
    Shader planarShader = Shader::fromFiles(MINE_FLIGHT_SHADER_DIR "/shadow.vert",
                                            MINE_FLIGHT_SHADER_DIR "/shadow.frag");
    Shader pointShader = Shader::fromFiles(MINE_FLIGHT_SHADER_DIR "/shadow.vert",
                                           MINE_FLIGHT_SHADER_DIR "/point_shadow.frag");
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

void Renderer::clear()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void Renderer::beginFrame(int width, int height, const glm::vec3& clearColor)
{
    glViewport(0, 0, width, height);
    glEnable(GL_DEPTH_TEST);
    glClearColor(clearColor.r, clearColor.g, clearColor.b, 1.0f);
    clear();
}

void Renderer::draw(const Mesh& mesh) const
{
    mesh.bind();
    glDrawElements(GL_TRIANGLES, mesh.indexCount(), GL_UNSIGNED_INT, nullptr);
}

void Renderer::drawShadowCasters(Shader& shader, std::span<const RenderObject> objects,
                                 const glm::mat4& lightViewProjection) const
{
    shader.setMat4("lightViewProjection", lightViewProjection);
    for (const auto& object : objects)
    {
        if (object.castsShadow)
        {
            shader.setMat4("model", object.model);
            draw(object.mesh);
        }
    }
}

void Renderer::renderScene(Shader& shader, std::span<const RenderObject> objects,
                           const SceneLighting& lights, const SceneView& view)
{
    const auto& directional = lights.directional;
    const auto& spot = lights.spot;
    const auto& point = lights.point;
    const glm::vec3 directionalDirection = glm::normalize(directional.direction);
    const glm::vec3 spotDirection = glm::normalize(spot.direction);
    const float extent = directional.shadowExtent;
    const glm::mat4 directionalViewProjection = glm::orthoRH_NO(-extent, extent, -extent, extent,
                                                               shadowNear, extent * 2.0f) *
        lightView(directional.shadowCenter - directionalDirection * extent, directionalDirection);
    const glm::mat4 spotViewProjection = glm::perspectiveRH_NO(spot.outerAngleRadians * 2.0f, 1.0f,
                                                              shadowNear, spot.range) *
        lightView(spot.position, spotDirection);
    const glm::mat4 pointProjection = glm::perspectiveRH_NO(std::numbers::pi_v<float> * 0.5f, 1.0f,
                                                           shadowNear, point.range);

    if (!shadows_)
    {
        shadows_ = std::make_unique<ShadowResources>();
    }

    GLint framebuffer = 0;
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &framebuffer);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    try
    {
        shadows_->planarShader.use();
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(3.0f, 4.0f);
        shadows_->directional.beginPass();
        drawShadowCasters(shadows_->planarShader, objects, directionalViewProjection);
        shadows_->spot.beginPass();
        drawShadowCasters(shadows_->planarShader, objects, spotViewProjection);
        glDisable(GL_POLYGON_OFFSET_FILL);

        shadows_->pointShader.use();
        shadows_->pointShader.setVec3("lightPosition", point.position);
        shadows_->pointShader.setFloat("lightRange", point.range);
        for (GLuint face = 0; face < cubeDirections.size(); ++face)
        {
            const glm::mat4 faceView = glm::lookAtRH(point.position, point.position + cubeDirections[face],
                                                    cubeUpVectors[face]);
            shadows_->point.beginPass(face);
            drawShadowCasters(shadows_->pointShader, objects, pointProjection * faceView);
        }
    }
    catch (...)
    {
        glDisable(GL_POLYGON_OFFSET_FILL);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(framebuffer));
        throw;
    }
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(framebuffer));

    beginFrame(view.width, view.height, view.clearColor);
    shader.use();
    shader.setInt("diffuseMap", Material::diffuseUnit);
    shader.setInt("specularMap", Material::specularUnit);
    shader.setInt("directionalShadowMap", directionalShadowUnit);
    shader.setInt("spotShadowMap", spotShadowUnit);
    shader.setInt("pointShadowMap", pointShadowUnit);
    shader.setMat4("viewProjection", view.viewProjection);
    shader.setMat4("directionalViewProjection", directionalViewProjection);
    shader.setMat4("spotViewProjection", spotViewProjection);
    shader.setVec3("cameraPosition", view.cameraPosition);
    shader.setVec3("ambientLight", lights.ambient);
    shader.setVec3("directionalLight.direction", directionalDirection);
    shader.setVec3("directionalLight.color", directional.color);
    shader.setVec3("spotLight.position", spot.position);
    shader.setVec3("spotLight.direction", spotDirection);
    shader.setVec3("spotLight.color", spot.color);
    shader.setFloat("spotLight.innerCos", std::cos(spot.innerAngleRadians));
    shader.setFloat("spotLight.outerCos", std::cos(spot.outerAngleRadians));
    shader.setFloat("spotLight.range", spot.range);
    shader.setVec3("pointLight.position", point.position);
    shader.setVec3("pointLight.color", point.color);
    shader.setFloat("pointLight.range", point.range);
    shadows_->directional.bind(directionalShadowUnit);
    shadows_->spot.bind(spotShadowUnit);
    shadows_->point.bind(pointShadowUnit);
    for (const auto& object : objects)
    {
        shader.setMat4("model", object.model);
        object.material.bind();
        draw(object.mesh);
    }
}
