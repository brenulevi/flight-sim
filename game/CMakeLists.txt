add_library(mine-flight-game STATIC
    scenes/flight_scene.cpp
    scenes/sandbox_scene.cpp
    flight/aircraft_instance.cpp
    flight/aircraft_autopilot.cpp
    flight/aircraft_structure.cpp
    flight/aircraft_crush.cpp
    voxel/voxel_grid.cpp
    flight/aircraft_crash.cpp
    flight/flight_assets.cpp
    flight/flight_audio.cpp
    flight/flight_camera.cpp
    flight/flight_controls.cpp
    flight/flight_world.cpp
    flight/ballistics.cpp
    flight/flight_weapons.cpp
    flight/flight_weapon_hud.cpp
    flight/airplane_mesh.cpp
    flight/flight_hud.cpp
    flight/flight_targeting.cpp
    flight/flight_target_hud.cpp
    flight/flight_model.cpp
    effects/impact_particles.cpp
    effects/aircraft_debris.cpp
    net/flight_session.cpp
    terrain/terrain.cpp
    terrain/terrain_lod.cpp
    terrain/terrain_collision.cpp
    terrain/terrain_streamer.cpp
)
target_include_directories(mine-flight-game PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(mine-flight-game PUBLIC engine Threads::Threads PRIVATE engine-net engine-audio)
target_compile_definitions(mine-flight-game PRIVATE
    MINE_FLIGHT_SHADER_DIR="${CMAKE_CURRENT_BINARY_DIR}/shaders"
    MINE_FLIGHT_AUDIO_DIR="${CMAKE_CURRENT_BINARY_DIR}/audio"
    MINE_FLIGHT_TEXTURE_DIR="${CMAKE_CURRENT_BINARY_DIR}/textures"
)

add_executable(mine-flight game.cpp)
set_target_properties(mine-flight PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
target_link_libraries(mine-flight PRIVATE engine-entry mine-flight-game engine-net)

add_executable(mine-flight-server net/server_main.cpp)
set_target_properties(mine-flight-server PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
target_link_libraries(mine-flight-server PRIVATE mine-flight-game)

foreach(shader IN ITEMS sandbox.vert sandbox.frag vertex_color.vert vertex_color.frag)
    configure_file("assets/shaders/${shader}" "shaders/${shader}" COPYONLY)
endforeach()

foreach(texture IN ITEMS wood_0066_color_1k.jpg wood_0066_roughness_1k.jpg)
    configure_file("assets/textures/${texture}" "textures/${texture}" COPYONLY)
endforeach()

foreach(clip IN ITEMS propeller.wav wind.wav gun.wav dirt_hit.wav metal_hit.wav crash.wav)
    configure_file("assets/audio/${clip}" "audio/${clip}" COPYONLY)
endforeach()

# Voxel destruction runs every physics step during a crash. At -O0 the glm-heavy
# loops are 10-20x slower, so keep these few files optimized (with symbols) in Debug.
option(MINE_FLIGHT_OPTIMIZE_DESTRUCTION_IN_DEBUG "Compile voxel destruction hot paths with -O2 in Debug builds" ON)
if(MINE_FLIGHT_OPTIMIZE_DESTRUCTION_IN_DEBUG AND NOT MSVC)
    set_source_files_properties(
        voxel/voxel_grid.cpp
        flight/aircraft_structure.cpp
        flight/aircraft_crush.cpp
        terrain/terrain.cpp
        PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Debug>:-O2>")
endif()
