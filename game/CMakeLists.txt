add_library(mine-flight-game STATIC
    scenes/aircraft_editor_scene.cpp
    scenes/flight_pause_menu.cpp
    scenes/flight_scene.cpp
    scenes/main_menu_scene.cpp
    scenes/sandbox_scene.cpp
    editor/aircraft_workshop.cpp
    editor/aircraft_editor_controls.cpp
    editor/aircraft_editor_gizmos.cpp
    editor/aircraft_editor_history.cpp
    editor/aircraft_editor_inspector.cpp
    editor/aircraft_editor_loadout.cpp
    editor/aircraft_editor_panels.cpp
    editor/aircraft_editor_parts.cpp
    editor/aircraft_editor_structure.cpp
    editor/aircraft_editor_tools.cpp
    editor/aircraft_editor_viewport.cpp
    flight/aircraft_instance.cpp
    flight/aircraft_bomb.cpp
    flight/aircraft_blueprint.cpp
    flight/aircraft_modules.cpp
    flight/aircraft_analysis.cpp
    flight/aircraft_autopilot.cpp
    flight/aircraft_structure.cpp
    flight/aircraft_crush.cpp
    flight/landing_gear.cpp
    world/world.cpp
    world/world_assets.cpp
    flight/flight_audio.cpp
    flight/flight_camera.cpp
    flight/flight_controls.cpp
    flight/flight_world.cpp
    weapons/ballistics.cpp
    weapons/projectile_weapon.cpp
    flight/flight_weapon_hud.cpp
    flight/airplane_mesh.cpp
    flight/flight_hud.cpp
    flight/flight_force_overlay.cpp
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
    MINE_FLIGHT_SHADER_DIR="${MINE_FLIGHT_RUNTIME_ASSET_ROOT}/game/shaders"
    MINE_FLIGHT_AUDIO_DIR="${MINE_FLIGHT_RUNTIME_ASSET_ROOT}/game/audio"
    MINE_FLIGHT_TEXTURE_DIR="${MINE_FLIGHT_RUNTIME_ASSET_ROOT}/game/textures"
    MINE_FLIGHT_ENGINE_PREFAB_DIR="${MINE_FLIGHT_RUNTIME_ASSET_ROOT}/game/engines"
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

foreach(prefab IN ITEMS flat_4.obj inline_6.obj radial_9.obj v12.obj engine_finishes.mtl)
    configure_file("assets/engines/${prefab}" "engines/${prefab}" COPYONLY)
endforeach()

foreach(clip IN ITEMS propeller.wav wind.wav gun.wav dirt_hit.wav metal_hit.wav crash.wav explosion.wav)
    configure_file("assets/audio/${clip}" "audio/${clip}" COPYONLY)
endforeach()

# Voxel destruction runs every physics step during a crash. At -O0 the glm-heavy
# loops are 10-20x slower, so keep these few files optimized (with symbols) in Debug.
if(MINE_FLIGHT_OPTIMIZE_DESTRUCTION_IN_DEBUG)
    mine_flight_optimize_debug_sources(
        flight/aircraft_structure.cpp
        flight/aircraft_blueprint.cpp
        flight/aircraft_analysis.cpp
        flight/flight_model.cpp
        flight/aircraft_crush.cpp
        effects/aircraft_debris.cpp
        terrain/terrain.cpp)
endif()
