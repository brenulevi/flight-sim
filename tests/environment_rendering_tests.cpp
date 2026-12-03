#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>

#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>

#include "application.h"
#include "platform/window.h"
#include "rendering/renderer.h"
#include "rendering/texture_cube.h"
#include "rendering/material.h"
#include "rendering/mesh.h"
#include "rendering/shader.h"
#include "rendering/render_system.h"
#include "rendering/vertex_buffer_layout.h"
#include "ecs/components.h"
#include "particles/particle_system.h"
#include "ui/ui_canvas.h"
#include "scene/scene.h"
#include "scene/scene_manager.h"

namespace
{
    void require(bool condition, const char* message)
    {
        if (!condition) throw std::runtime_error(message);
    }

    using Pixel = std::array<unsigned char, 4>;

    Pixel centerPixel()
    {
        Pixel pixel;
        glReadPixels(32, 32, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, pixel.data());
        return pixel;
    }

    void requirePixel(const Pixel& expected, const char* message)
    {
        const auto actual = centerPixel();
        for (int channel = 0; channel < 3; ++channel)
        {
            require(std::abs(static_cast<int>(actual[channel]) - expected[channel]) <= 2, message);
        }
    }

    class EnvironmentScene final : public Scene
    {
    public:
        void update(const SceneUpdate&) override {}

    };

    void environmentRendering(Renderer& renderer)
    {
        EnvironmentScene scene;
        Scene& interface = scene;
        auto& environment = interface.environment();
        environment.sky.color = {0.2f, 0.4f, 0.6f};
        renderer.renderScene(interface, 64, 64);
        requirePixel({51, 102, 153, 255}, "Scene background color was ignored");

        const std::array<Pixel, 6> pixels{{
            {220, 20, 20, 255}, {20, 220, 20, 255}, {20, 20, 220, 255},
            {220, 220, 20, 255}, {220, 20, 220, 255}, {20, 220, 220, 255},
        }};
        std::array<std::span<const unsigned char>, 6> faces;
        for (std::size_t i = 0; i < faces.size(); ++i) faces[i] = pixels[i];
        environment.sky.skybox = std::make_shared<TextureCube>(1, faces);
        const std::array directions{
            glm::vec3{1, 0, 0}, glm::vec3{-1, 0, 0}, glm::vec3{0, 1, 0},
            glm::vec3{0, -1, 0}, glm::vec3{0, 0, 1}, glm::vec3{0, 0, -1},
        };
        for (std::size_t i = 0; i < directions.size(); ++i)
        {
            const auto up = std::abs(directions[i].y) > 0.99f ? glm::vec3{0, 0, 1} : glm::vec3{0, 1, 0};
            scene.camera().lookAt(glm::vec3{0}, directions[i], up);
            renderer.renderScene(interface, 64, 64);
            requirePixel(pixels[i], "Skybox orientation or face order is incorrect");
        }
        const glm::vec3 camera{1000, -200, 700};
        scene.camera().lookAt(camera, camera + glm::vec3{0, 0, -1}, glm::vec3{0, 1, 0});
        renderer.renderScene(interface, 64, 64);
        requirePixel(pixels[5], "Camera translation moved the skybox");

        environment.sky.rotationRadians = glm::radians(90.0f);
        renderer.renderScene(interface, 64, 64);
        requirePixel(pixels[0], "Skybox rotation setting was ignored");
        environment.sky.intensity = 0.5f;
        renderer.renderScene(interface, 64, 64);
        requirePixel({110, 10, 10, 255}, "Skybox intensity setting was ignored");
        float depth = 0.0f;
        glReadPixels(32, 32, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &depth);
        require(std::abs(depth - 1.0f) < 0.0001f, "Skybox wrote into the depth buffer");
        GLboolean writes = GL_FALSE;
        glGetBooleanv(GL_DEPTH_WRITEMASK, &writes);
        require(writes == GL_TRUE && glIsEnabled(GL_DEPTH_TEST), "Skybox did not restore depth rendering");

        environment.sky.skybox.reset();
        renderer.renderScene(interface, 64, 64);
        requirePixel({51, 102, 153, 255}, "Removing the skybox did not restore the solid background");

        environment.sky.color = {0.6f, 0.7f, 0.8f};
        environment.sky.intensity = 1.0f;
        environment.sky.gradient.emplace();
        const auto sun = scene.registry().create();
        scene.registry().emplace<Transform>(sun, Transform{{0, 0, 0},
            glm::quatLookAtRH(glm::normalize(glm::vec3{-1, -0.3f, 0}), {0, 1, 0})});
        scene.registry().emplace<DirectionalLightComponent>(sun, glm::vec3{1});
        scene.camera().lookAt(camera, camera + glm::vec3{-1, 0, 0});
        renderer.renderScene(interface, 64, 64);
        const auto awayFromSun = centerPixel();
        scene.camera().lookAt(camera, camera + glm::vec3{1, 0, 0});
        renderer.renderScene(interface, 64, 64);
        require(centerPixel()[0] > awayFromSun[0] + 15, "Procedural sky did not follow the directional light");
        scene.camera().lookAt(camera, camera + glm::vec3{0, 1, 0}, {0, 0, 1});
        renderer.renderScene(interface, 64, 64);
        requirePixel({61, 120, 184, 255}, "Procedural sky did not reach its zenith color");
        glReadPixels(32, 32, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &depth);
        require(std::abs(depth - 1.0f) < 0.0001f, "Procedural sky wrote into the depth buffer");

        auto invalidFaces = faces;
        invalidFaces[3] = {};
        bool rejected = false;
        try { TextureCube invalid(1, invalidFaces); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "Cubemap accepted a missing face");
        require(glGetError() == GL_NO_ERROR, "Environment rendering produced an OpenGL error");
    }

    void materialRendering(Renderer& renderer)
    {
        const char* vertex = R"(#version 330 core
            layout(location=0) in vec3 position;
            uniform mat4 model, viewProjection, directionalViewProjection;
            out vec4 shadowPosition;
            void main() {
                vec4 world = model * vec4(position,1);
                gl_Position = viewProjection * world;
                shadowPosition = directionalViewProjection * world;
            })";
        auto shader = std::make_shared<Shader>(vertex, R"(#version 330 core
            uniform vec3 materialTint, ambientLight;
            out vec4 color;
            void main() { color = vec4(materialTint * ambientLight, 1); })");
        const std::array vertices{glm::vec3{-0.8f,-0.8f,0}, glm::vec3{0.8f,-0.8f,0},
                                  glm::vec3{0.8f,0.8f,0}, glm::vec3{-0.8f,0.8f,0}};
        const std::array indices{0u,1u,2u,0u,2u,3u};
        auto mesh = std::make_shared<Mesh>(std::as_bytes(std::span(vertices)), indices,
            VertexBufferLayout(sizeof(glm::vec3), {{0,3,GL_FLOAT,GL_FALSE,0}}));
        auto leftMaterial = std::make_shared<Material>(shader);
        auto rightMaterial = std::make_shared<Material>(shader);
        leftMaterial->tint = {1,0,0};
        rightMaterial->tint = {0,0,1};
        entt::registry entities;
        const auto parent = entities.create();
        entities.emplace<Transform>(parent, Transform{{-0.5f,0,0}});
        const auto left = entities.create();
        entities.emplace<Transform>(left, Transform{glm::vec3{0}, glm::quat{1,0,0,0}, glm::vec3{0.4f}});
        entities.emplace<Parent>(left, parent);
        entities.emplace<MeshRenderer>(left, mesh, leftMaterial);
        const auto right = entities.create();
        entities.emplace<Transform>(right, Transform{{0.5f,0,0}, glm::quat{1,0,0,0}, glm::vec3{0.4f}});
        entities.emplace<MeshRenderer>(right, mesh, rightMaterial);
        SceneEnvironment environment;
        environment.ambientLight = {1,1,1};
        const Renderer::SceneView view{64,64,glm::mat4{1},glm::mat4{1},{0,0,2}};
        RenderQueue queue;
        const auto render = [&] {
            queue.clear();
            collectRenderItems(entities, queue);
            renderer.renderScene(queue, {}, environment, view);
        };
        const auto check = [&](int x, Pixel expected, const char* message) {
            Pixel actual;
            glReadPixels(x,32,1,1,GL_RGBA,GL_UNSIGNED_BYTE,actual.data());
            for (int i=0;i<3;++i) require(std::abs(static_cast<int>(actual[i])-expected[i])<=2,message);
        };
        render();
        check(16,{255,0,0,255},"Parented mesh did not use its material");
        check(48,{0,0,255,255},"Materials sharing a shader lost their individual parameters");
        leftMaterial->tint = {0,1,0};
        render();
        check(16,{0,255,0,255},"Material edits did not reach rendering");
        entities.get<MeshRenderer>(left).visible = false;
        render();
        check(16,{0,0,0,255},"Invisible mesh was still rendered");

        EnvironmentScene automaticScene;
        automaticScene.environment().ambientLight = {1,1,1};
        automaticScene.camera().lookAt({0,0,2},{0,0,0});
        const auto center = automaticScene.registry().create();
        automaticScene.registry().emplace<Transform>(center,
            Transform{glm::vec3{0},glm::quat{1,0,0,0},glm::vec3{0.35f}});
        automaticScene.registry().emplace<MeshRenderer>(center,mesh,leftMaterial);
        automaticScene.addRenderSource([&](RenderQueue& geometry) {
            require(geometry.size() == 1,"Engine did not collect scene meshes before extra geometry");
            geometry.push_back({*mesh,*rightMaterial,
                glm::translate(glm::mat4{1},{0.5f,0,0}) * glm::scale(glm::mat4{1},glm::vec3{0.2f})});
        });
        renderer.renderScene(automaticScene,64,64);
        requirePixel({0,255,0,255},"Engine did not render scene-owned meshes using its camera and environment");
        check(48,{0,0,255,255},"Engine did not draw registered extra geometry");

        auto shadowShader = std::make_shared<Shader>(vertex, R"(#version 330 core
            in vec4 shadowPosition;
            uniform sampler2D directionalShadowMap;
            uniform vec3 materialTint;
            out vec4 color;
            void main() {
                vec3 p = shadowPosition.xyz / shadowPosition.w * 0.5 + 0.5;
                float visibility = p.z - 0.002 <= texture(directionalShadowMap,p.xy).r ? 1.0 : 0.0;
                color = vec4(materialTint * visibility,1);
            })");
        auto receiverMaterial = std::make_shared<Material>(shadowShader);
        SceneLighting lights;
        lights.directional.direction = {0,0,-1};
        lights.directional.color = {1,1,1};
        lights.directional.shadowExtent = 2;
        lights.directional.shadows.resolution = 64;
        const glm::mat4 receiver = glm::translate(glm::mat4{1}, {0,0,-0.5f});
        auto caster = glm::translate(glm::mat4{1},{0,0,0.5f}) * glm::scale(glm::mat4{1},glm::vec3{0.3f});
        RenderQueue shadows{{*mesh,*receiverMaterial,receiver,false},{*mesh,*rightMaterial,caster,true}};
        renderer.renderScene(shadows,lights,environment,view);
        requirePixel({0,0,0,255},"Mesh did not cast a shadow through the shared renderer");
        shadows[1].castsShadow = false;
        renderer.renderScene(shadows,lights,environment,view);
        requirePixel({255,255,255,255},"Shadow cache retained a disabled caster");
        shadows[1].castsShadow = true;
        renderer.renderScene(shadows,lights,environment,view);
        requirePixel({0,0,0,255},"Re-enabled shadow caster was not rendered");
        shadows[1].model = glm::translate(glm::mat4{1},{1.5f,0,0.5f}) * glm::scale(glm::mat4{1},glm::vec3{0.3f});
        renderer.renderScene(shadows,lights,environment,view);
        requirePixel({255,255,255,255},"Shadow cache ignored a moving caster");
        shadows[0].wireframe = WireframeStyle{1,{0,1,0},{1,1,0}};
        renderer.renderScene(shadows,lights,environment,view);
        GLboolean writes = GL_FALSE;
        glGetBooleanv(GL_DEPTH_WRITEMASK,&writes);
        require(writes == GL_TRUE && glGetError() == GL_NO_ERROR,"Material/wireframe rendering corrupted OpenGL state");
    }

    void uiAndParticleRendering(Renderer& renderer)
    {
        renderer.beginFrame(64,64,{0,0,0});
        UiCanvas canvas;
        canvas.clear({32,32});
        canvas.rectangle({8,8},{16,16},{1,0,0,1});
        canvas.text({2,2},"A",1,{1,1,1,1});
        glEnable(GL_CULL_FACE);
        glBlendFunc(GL_ONE,GL_ZERO);
        glBlendEquation(GL_FUNC_REVERSE_SUBTRACT);
        renderer.renderUi(canvas);
        requirePixel({255,0,0,255},"UI orthographic rectangle was misplaced or culled");
        Pixel letter;
        glReadPixels(7,59,1,1,GL_RGBA,GL_UNSIGNED_BYTE,letter.data());
        require(letter[0]>250 && letter[1]>250 && letter[2]>250,"Engine text glyph did not render");
        GLint blendSource=0,blendEquation=0;
        glGetIntegerv(GL_BLEND_SRC_RGB,&blendSource);
        glGetIntegerv(GL_BLEND_EQUATION_RGB,&blendEquation);
        require(glIsEnabled(GL_CULL_FACE) && blendSource==GL_ONE && blendEquation==GL_FUNC_REVERSE_SUBTRACT,
                "UI renderer did not restore culling or blend state");
        glDisable(GL_CULL_FACE);
        glBlendEquation(GL_FUNC_ADD);
        glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);

        EnvironmentScene scene;
        scene.camera().lookAt({0,0,2},{0,0,0});
        auto far = std::make_shared<ParticleSystem>();
        auto near = std::make_shared<ParticleSystem>();
        ParticleSpawn spawn;
        spawn.position={0,0,-1}; spawn.acceleration={0,0,0};
        spawn.radius=spawn.endRadius=0.5f; spawn.color={0,0,1,0.5f};
        far->emit(spawn);
        spawn.position={0,0,0}; spawn.color={1,0,0,0.5f}; near->emit(spawn);
        scene.registry().emplace<ParticleEmitter>(scene.registry().create(),far);
        const auto nearEntity=scene.registry().create();
        scene.registry().emplace<ParticleEmitter>(nearEntity,near);
        renderer.renderScene(scene,64,64);
        requirePixel({128,0,64,255},"Particle emitters were not globally sorted back to front");
        float depth=0;
        glReadPixels(32,32,1,1,GL_DEPTH_COMPONENT,GL_FLOAT,&depth);
        require(std::abs(depth-1)<0.0001f,"Transparent particles wrote into the depth buffer");
        scene.registry().get<ParticleEmitter>(nearEntity).visible=false;
        renderer.renderScene(scene,64,64);
        requirePixel({0,0,128,255},"Hidden particle emitter was still rendered");
        scene.registry().get<ParticleEmitter>(nearEntity).visible=true;

        renderer.beginFrame(64,64,{0,1,0});
        glClearDepth(0); glClear(GL_DEPTH_BUFFER_BIT); glClearDepth(1);
        renderer.renderParticles(scene.registry(),{64,64,scene.camera().projection(1),scene.camera().view(),scene.camera().position()});
        requirePixel({0,255,0,255},"Particles ignored opaque-world depth");

        scene.addUiLayer([](UiCanvas& ui,const RenderView&) {
            ui.setSize({32,32}); ui.rectangle({8,8},{16,16},{0,1,0,1});
        });
        scene.addUiLayer([](UiCanvas& ui,const RenderView&) {
            require(ui.size()==glm::vec2{64,64},"UI layer inherited another layer's logical size");
            ui.text({4,4},"A",2,{1,1,1,1});
        });
        scene.addOverlayPass([](const RenderView&) {
            requirePixel({0,255,0,255},"Custom overlay ran before engine UI layers");
        });
        renderer.renderScene(scene,64,64);
        requirePixel({0,255,0,255},"Scene UI did not render above world particles");
        require(glGetError()==GL_NO_ERROR,"Engine UI or particles produced an OpenGL error");
    }

    struct LifecycleState
    {
        int updates = 0;
        int renders = 0;
        bool destroyedWithContext = false;
        int sources = 0;
        int effects = 0;
        int enters = 0;
        int exits = 0;
    };

    class LifecycleScene final : public Scene
    {
    public:
        LifecycleScene(LifecycleState& state, bool fail, std::string next = {})
            : state_(state), fail_(fail), next_(std::move(next))
        {
            addRenderSource([this](RenderQueue&) {
                require(state_.updates == state_.sources + 1, "Scene sources did not run after update");
                ++state_.sources;
            });
            addEffectPass([this](const RenderView& view) {
                require(state_.sources == state_.effects + 1 && view.width > 0 && view.height > 0,
                        "Effect pass ran before scene geometry or lost the camera view");
                GLboolean writes = GL_TRUE;
                glGetBooleanv(GL_DEPTH_WRITEMASK, &writes);
                require(glIsEnabled(GL_DEPTH_TEST) && !writes && glIsEnabled(GL_BLEND),
                        "Effect pass did not receive depth-tested transparent rendering state");
                ++state_.effects;
            });
            addOverlayPass([this](const RenderView&) {
                require(state_.effects == state_.renders + 1, "Overlay ran before effects");
                require(!glIsEnabled(GL_DEPTH_TEST) && glIsEnabled(GL_BLEND), "Overlay state was not prepared by engine");
                ++state_.renders;
                if (fail_) throw std::runtime_error("Scene render failure");
            });
        }
        ~LifecycleScene() override { state_.destroyedWithContext = glfwGetCurrentContext() != nullptr; }
        void onEnter() override { ++state_.enters; }
        void onExit() noexcept override { ++state_.exits; }

        void update(const SceneUpdate& frame) override
        {
            require(frame.inputWidth > 0 && frame.inputHeight > 0 && frame.deltaSeconds >= 0.0f,
                    "Application passed invalid frame information");
            ++state_.updates;
            if (!next_.empty())
            {
                frame.scenes.requestScene(next_);
                require(frame.scenes.active() == this, "Scene was replaced inside its own update");
            }
            else if (state_.updates == 3) glfwSetWindowShouldClose(glfwGetCurrentContext(), GLFW_TRUE);
        }

    private:
        LifecycleState& state_;
        bool fail_;
        std::string next_;
    };

    void voxelParticleRendering(Renderer& renderer)
    {
        entt::registry entities;
        auto particles=std::make_shared<ParticleSystem>(8);
        entities.emplace<ParticleEmitter>(entities.create(),particles);
        ParticleSpawn cube;
        cube.position={0,0,0}; cube.acceleration={0,0,0};
        cube.radius=cube.endRadius=0.5f;
        cube.color={1,0,0,1}; cube.shape=ParticleShape::Voxel;
        particles->emit(cube);
        auto behind=cube;
        behind.position.z=-1; behind.color={0,1,0,1}; behind.shape=ParticleShape::Disc;
        particles->emit(behind);
        PerspectiveCamera camera(glm::radians(64.0f),0.1f,20);
        camera.lookAt({0,0,2},{0,0,0});
        renderer.beginFrame(64,64,{0,0,0});
        glDepthMask(GL_FALSE);
        glEnable(GL_CULL_FACE); glDisable(GL_BLEND);
        glBlendFunc(GL_ONE,GL_ZERO); glBlendEquation(GL_FUNC_REVERSE_SUBTRACT);
        renderer.renderParticles(entities,{64,64,camera.projection(1),camera.view(),camera.position()});
        const auto pixel=centerPixel();
        require(pixel[0]>100 && pixel[1]<3 && pixel[2]<3,"Voxel cube failed to render or occlude a sprite behind it");
        float depth=1;
        glReadPixels(32,32,1,1,GL_DEPTH_COMPONENT,GL_FLOAT,&depth);
        require(depth<0.99f,"Opaque voxel debris failed to write depth");
        GLboolean writes=GL_TRUE;
        glGetBooleanv(GL_DEPTH_WRITEMASK,&writes);
        GLint source=0,equation=0;
        glGetIntegerv(GL_BLEND_SRC_RGB,&source); glGetIntegerv(GL_BLEND_EQUATION_RGB,&equation);
        require(writes==GL_FALSE && glIsEnabled(GL_CULL_FACE) && !glIsEnabled(GL_BLEND) && source==GL_ONE && equation==GL_FUNC_REVERSE_SUBTRACT,
                "Mixed voxel/sprite rendering failed to restore OpenGL state");
        glDepthMask(GL_TRUE); glDisable(GL_CULL_FACE);
        glBlendEquation(GL_FUNC_ADD); glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        require(glGetError()==GL_NO_ERROR,"Voxel particle rendering produced an OpenGL error");
    }

    void applicationLifecycle(bool fail)
    {
        require(Window::initializePlatform(), "Could not initialize display for application lifecycle test");
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        LifecycleState state;
        {
            Application application({64, 64, "Application lifecycle tests"});
            bool rejectedEmpty = false;
            try { application.run(); }
            catch (const std::logic_error&) { rejectedEmpty = true; }
            require(rejectedEmpty, "Application accepted a missing initial scene");

            application.scenes().registerScene("test", [&] { return std::make_unique<LifecycleScene>(state, fail); });
            application.scenes().requestScene("test");

            bool threw = false;
            try { application.run(); }
            catch (const std::runtime_error&) { threw = true; }
            require(threw == fail, "Application did not propagate the scene exception");
            require(state.destroyedWithContext, "Application destroyed the scene after its OpenGL context");
            require(application.scenes().active() == nullptr, "Application retained a scene after leaving its loop");
            require(state.updates == (fail ? 1 : 3) && state.renders == state.updates,
                    "Application did not update and render the active scene");
            require(state.enters == 1 && state.exits == 1, "Application skipped scene lifecycle hooks");
            require(state.sources == state.updates && state.effects == state.updates,
                    "Engine skipped registered geometry or effect passes");
            GLboolean writes = GL_FALSE;
            glGetBooleanv(GL_DEPTH_WRITEMASK, &writes);
            require(glIsEnabled(GL_DEPTH_TEST) && writes && !glIsEnabled(GL_BLEND),
                    "Engine did not restore rendering state on frame completion or failure");
        }
        require(glfwGetCurrentContext() == nullptr, "Application left its OpenGL context alive");
    }

    void applicationTransitions()
    {
        require(Window::initializePlatform(), "Could not initialize display for scene switching test");
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        LifecycleState first, second;
        Application application({64, 64, "Scene switching tests"});
        application.scenes().registerScene("first", [&] {
            return std::make_unique<LifecycleScene>(first, false, "second");
        });
        application.scenes().registerScene("second", [&] {
            return std::make_unique<LifecycleScene>(second, false);
        });
        application.scenes().requestScene("first");
        application.run();
        require(first.updates == 1 && first.renders == 1 && second.updates == 3 && second.renders == 3,
                "Scene switch did not take effect at the next frame boundary");
        require(first.enters == 1 && first.exits == 1 && second.enters == 1 && second.exits == 1,
                "Scene switch repeated or skipped lifecycle hooks");
        require(first.destroyedWithContext && second.destroyedWithContext, "Scene switching lost context lifetime");
    }
}

int main()
{
    try
    {
        require(Window::initializePlatform(), "GLFW initialization failed; rendering tests need a display");
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        {
            Window window(64, 64, "Environment rendering tests");
            Renderer renderer;
            environmentRendering(renderer);
            materialRendering(renderer);
            uiAndParticleRendering(renderer);
            voxelParticleRendering(renderer);
        }
        applicationLifecycle(false);
        applicationLifecycle(true);
        applicationTransitions();
        std::cout << "Scene environment rendering and application lifecycle checks passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
