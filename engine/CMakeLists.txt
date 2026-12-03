add_subdirectory(net)
add_subdirectory(audio)

add_library(engine STATIC
    application.cpp
    frame_trace.cpp
    scene/environment.cpp
    scene/scene.cpp
    scene/scene_manager.cpp
    platform/input.cpp
    platform/window.cpp
    physics/physics_world.cpp
    rendering/image_data.cpp
    rendering/index_buffer.cpp
    rendering/lighting.cpp
    rendering/material.cpp
    rendering/mesh.cpp
    rendering/obj_geometry.cpp
    rendering/perspective_camera.cpp
    rendering/orthographic_camera.cpp
    ui/bitmap_font.cpp
    ui/ui_canvas.cpp
    ui/ui_renderer.cpp
    particles/particle_system.cpp
    particles/particle_renderer.cpp
    rendering/renderer.cpp
    rendering/render_system.cpp
    rendering/scene_renderer.cpp
    rendering/shader.cpp
    rendering/shadow_map.cpp
    rendering/texture_2d.cpp
    rendering/texture_cube.cpp
    rendering/vertex_array.cpp
    rendering/vertex_buffer.cpp
    rendering/vertex_buffer_layout.cpp
    voxel/voxel_grid.cpp
)
target_compile_features(engine PUBLIC cxx_std_20)
target_include_directories(engine PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(engine SYSTEM PRIVATE "${PROJECT_SOURCE_DIR}/vendor/stb")
target_compile_definitions(engine PUBLIC
    GLFW_INCLUDE_NONE
    ENGINE_SHADER_DIR="${MINE_FLIGHT_RUNTIME_ASSET_ROOT}/engine/shaders"
)
# Only the window needs the display backend, so changing it rebuilds one file.
set_property(SOURCE platform/window.cpp APPEND PROPERTY
    COMPILE_DEFINITIONS ENGINE_DISPLAY_PLATFORM="${MINE_FLIGHT_PLATFORM}")
target_link_libraries(engine
    PUBLIC glfw glad glm::glm EnTT::EnTT
    PRIVATE Threads::Threads Jolt::Jolt
)

if(MINE_FLIGHT_OPTIMIZE_DESTRUCTION_IN_DEBUG)
    mine_flight_optimize_debug_sources(
        particles/particle_system.cpp
        particles/particle_renderer.cpp
        voxel/voxel_grid.cpp)
endif()

# Games provide configureGame(); tools and tests can link engine with their own main.
add_library(engine-entry STATIC entry_point.cpp)
target_link_libraries(engine-entry PUBLIC engine)

foreach(shader IN ITEMS shadow.vert shadow.frag point_shadow.frag skybox.vert skybox.frag wireframe.vert wireframe.frag
                        atmosphere.glsl ui.vert ui.frag particles.vert particles.frag)
    configure_file("assets/shaders/${shader}" "shaders/${shader}" COPYONLY)
endforeach()
