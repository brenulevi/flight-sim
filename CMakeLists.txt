cmake_minimum_required(VERSION 3.28)

project(MineFlight LANGUAGES C CXX)

include(FetchContent)
find_package(Threads REQUIRED)

set(GLFW_BUILD_DOCS OFF)
set(GLFW_BUILD_EXAMPLES OFF)
set(GLFW_BUILD_TESTS OFF)
set(GLFW_INSTALL OFF)

set(GLM_BUILD_LIBRARY OFF)
set(GLM_BUILD_TESTS OFF)
set(GLM_BUILD_INSTALL OFF)

FetchContent_Declare(glfw
    URL https://codeload.github.com/glfw/glfw/tar.gz/refs/tags/3.4
)
FetchContent_Declare(glm
    URL https://codeload.github.com/g-truc/glm/tar.gz/refs/tags/1.0.3
)
FetchContent_MakeAvailable(glfw glm)

FetchContent_Declare(entt
    URL https://codeload.github.com/skypjack/entt/zip/refs/tags/v4.0.0
    URL_HASH SHA256=6cae22c98a6a463b4152c65bfc3593cfaf6fda60b9bb65771d0752365af4fe83
)
FetchContent_Declare(joltphysics
    URL https://codeload.github.com/jrouwe/JoltPhysics/tar.gz/refs/tags/v5.7.0
    URL_HASH SHA256=9a0a405f2375dc4bd9f72486c56e1cbc7794c6a62e42fc48fadea45dfc93dacc
    SOURCE_SUBDIR Build
)
set(OVERRIDE_CXX_FLAGS OFF)
set(INTERPROCEDURAL_OPTIMIZATION OFF)
set(ENABLE_ALL_WARNINGS OFF)
set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF)
set(PROFILER_IN_DEBUG_AND_RELEASE OFF)
set(ENABLE_OBJECT_STREAM OFF)
set(ENABLE_INSTALL OFF)
set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF)
set(JPH_USE_DX12 OFF)
set(JPH_USE_VK OFF)
set(JPH_USE_MTL OFF)
set(JPH_USE_CPU_COMPUTE OFF)
# Use the baseline x86-64 instruction set for distributed builds.
foreach(feature IN ITEMS SSE4_1 SSE4_2 AVX AVX2 LZCNT TZCNT F16C FMADD)
    set(USE_${feature} OFF)
endforeach()
FetchContent_MakeAvailable(entt joltphysics)

add_library(glad STATIC vendor/glad/src/gl.c)
target_include_directories(glad SYSTEM PUBLIC vendor/glad/include)
target_compile_features(glad PRIVATE c_std_99)

set(MINE_FLIGHT_SHADER_DIR "${CMAKE_CURRENT_BINARY_DIR}/shaders")
foreach(shader IN ITEMS sandbox.vert sandbox.frag shadow.vert shadow.frag point_shadow.frag terrain.vert terrain.frag
                        flight_hud.vert flight_hud.frag impact_particles.vert impact_particles.frag)
    configure_file("assets/shaders/${shader}" "${MINE_FLIGHT_SHADER_DIR}/${shader}" COPYONLY)
endforeach()

set(MINE_FLIGHT_TEXTURE_DIR "${CMAKE_CURRENT_BINARY_DIR}/textures")
foreach(texture IN ITEMS wood_0066_color_1k.jpg wood_0066_roughness_1k.jpg)
    configure_file("assets/textures/${texture}" "${MINE_FLIGHT_TEXTURE_DIR}/${texture}" COPYONLY)
endforeach()

add_executable(mine-flight
    src/application.cpp
    src/input.cpp
    src/main.cpp
    src/sandbox_scene.cpp
    src/window.cpp
    src/flight/airplane_mesh.cpp
    src/flight/flight_hud.cpp
    src/flight/flight_model.cpp
    src/physics/physics_world.cpp
    src/rendering/index_buffer.cpp
    src/rendering/material.cpp
    src/rendering/mesh.cpp
    src/rendering/perspective_camera.cpp
    src/rendering/renderer.cpp
    src/rendering/shader.cpp
    src/rendering/shadow_map.cpp
    src/rendering/texture_2d.cpp
    src/rendering/vertex_array.cpp
    src/rendering/vertex_buffer.cpp
    src/rendering/vertex_buffer_layout.cpp
    src/world/terrain.cpp
    src/world/impact_particles.cpp
    src/world/terrain_streamer.cpp
    src/world/world_scene.cpp
)
target_compile_features(mine-flight PRIVATE cxx_std_20)
set_target_properties(mine-flight PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(mine-flight PRIVATE src)
target_compile_definitions(mine-flight PRIVATE
    GLFW_INCLUDE_NONE
    MINE_FLIGHT_SHADER_DIR="${MINE_FLIGHT_SHADER_DIR}"
    MINE_FLIGHT_TEXTURE_DIR="${MINE_FLIGHT_TEXTURE_DIR}"
)
target_include_directories(mine-flight SYSTEM PRIVATE vendor/stb)
target_link_libraries(mine-flight PRIVATE glfw glad glm::glm Threads::Threads EnTT::EnTT Jolt::Jolt)
