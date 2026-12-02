add_executable(terrain-physics-tests
    terrain_physics_tests.cpp
    "${PROJECT_SOURCE_DIR}/game/terrain/terrain.cpp"
    "${PROJECT_SOURCE_DIR}/game/terrain/terrain_lod.cpp"
    "${PROJECT_SOURCE_DIR}/game/terrain/terrain_collision.cpp"
    "${PROJECT_SOURCE_DIR}/game/voxel/voxel_grid.cpp"
)
target_include_directories(terrain-physics-tests PRIVATE "${PROJECT_SOURCE_DIR}/game")
target_link_libraries(terrain-physics-tests PRIVATE engine)
add_test(NAME terrain-physics COMMAND terrain-physics-tests)

add_executable(voxel-damage-tests voxel_damage_tests.cpp)
target_link_libraries(voxel-damage-tests PRIVATE mine-flight-game)
add_test(NAME voxel-damage COMMAND voxel-damage-tests)

add_executable(aircraft-design-tests aircraft_design_tests.cpp)
target_link_libraries(aircraft-design-tests PRIVATE mine-flight-game)
add_test(NAME aircraft-design COMMAND aircraft-design-tests)

add_executable(lighting-tests lighting_tests.cpp)
target_link_libraries(lighting-tests PRIVATE engine)
add_test(NAME lighting COMMAND lighting-tests)

add_executable(scene-manager-tests scene_manager_tests.cpp)
target_link_libraries(scene-manager-tests PRIVATE engine)
add_test(NAME scene-manager COMMAND scene-manager-tests)

add_executable(render-system-tests render_system_tests.cpp)
target_link_libraries(render-system-tests PRIVATE engine)
add_test(NAME render-system COMMAND render-system-tests)

add_executable(ui-tests ui_tests.cpp)
target_link_libraries(ui-tests PRIVATE engine)
add_test(NAME ui COMMAND ui-tests)

add_executable(particle-tests particle_tests.cpp)
target_link_libraries(particle-tests PRIVATE engine)
add_test(NAME particles COMMAND particle-tests)

add_executable(audio-mixer-tests audio_mixer_tests.cpp)
target_link_libraries(audio-mixer-tests PRIVATE engine-audio)
add_test(NAME audio-mixer COMMAND audio-mixer-tests "${PROJECT_BINARY_DIR}/game/audio")

option(MINE_FLIGHT_RENDER_TESTS "Build tests requiring a display and OpenGL 3.3" OFF)
if(MINE_FLIGHT_RENDER_TESTS)
    add_executable(terrain-streamer-tests terrain_streamer_tests.cpp)
    target_link_libraries(terrain-streamer-tests PRIVATE mine-flight-game)
    add_test(NAME terrain-streamer COMMAND terrain-streamer-tests)
    set_tests_properties(terrain-streamer PROPERTIES LABELS "display" TIMEOUT 60)
    add_executable(flight-world-tests flight_world_tests.cpp)
    target_link_libraries(flight-world-tests PRIVATE mine-flight-game)
    add_test(NAME flight-world COMMAND flight-world-tests)
    set_tests_properties(flight-world PROPERTIES LABELS "display" TIMEOUT 30)
    add_executable(multiplayer-tests multiplayer_tests.cpp)
    target_link_libraries(multiplayer-tests PRIVATE mine-flight-game engine-net)
    add_test(NAME multiplayer COMMAND multiplayer-tests)
    set_tests_properties(multiplayer PROPERTIES LABELS "display;network" TIMEOUT 30)
    add_executable(environment-rendering-tests environment_rendering_tests.cpp)
    target_link_libraries(environment-rendering-tests PRIVATE engine)
    add_test(NAME environment-rendering COMMAND environment-rendering-tests)
    set_tests_properties(environment-rendering PROPERTIES LABELS "display")

    # This executable supplies only configureGame(), exercising the engine's main.
    add_executable(entry-point-tests entry_point_game.cpp)
    target_link_libraries(entry-point-tests PRIVATE engine-entry)
    add_test(NAME entry-point COMMAND entry-point-tests)
    add_test(NAME entry-point-invalid-scene COMMAND entry-point-tests --missing-scene)
    set_tests_properties(entry-point entry-point-invalid-scene PROPERTIES LABELS "display")
    set_tests_properties(entry-point-invalid-scene PROPERTIES WILL_FAIL TRUE)
endif()

add_executable(terrain-lod-tests terrain_lod_tests.cpp)
target_link_libraries(terrain-lod-tests PRIVATE mine-flight-game)
add_test(NAME terrain-lod COMMAND terrain-lod-tests)

add_executable(crush-tests crush_tests.cpp)
target_link_libraries(crush-tests PRIVATE mine-flight-game)
add_test(NAME crush COMMAND crush-tests)

add_executable(flight-model-tests flight_model_tests.cpp)
target_link_libraries(flight-model-tests PRIVATE mine-flight-game)
add_test(NAME flight-model COMMAND flight-model-tests)

add_executable(landing-gear-tests landing_gear_tests.cpp)
target_link_libraries(landing-gear-tests PRIVATE mine-flight-game)
add_test(NAME landing-gear COMMAND landing-gear-tests)

add_executable(aircraft-autopilot-tests aircraft_autopilot_tests.cpp)
target_link_libraries(aircraft-autopilot-tests PRIVATE mine-flight-game)
add_test(NAME aircraft-autopilot COMMAND aircraft-autopilot-tests)
set_tests_properties(aircraft-autopilot PROPERTIES TIMEOUT 60)

add_executable(flight-targeting-tests flight_targeting_tests.cpp)
target_link_libraries(flight-targeting-tests PRIVATE mine-flight-game)
add_test(NAME flight-targeting COMMAND flight-targeting-tests)

add_executable(flight-camera-tests flight_camera_tests.cpp)
target_link_libraries(flight-camera-tests PRIVATE mine-flight-game)
add_test(NAME flight-camera COMMAND flight-camera-tests)

add_executable(flight-weapons-tests flight_weapons_tests.cpp)
target_link_libraries(flight-weapons-tests PRIVATE mine-flight-game)
add_test(NAME flight-weapons COMMAND flight-weapons-tests)
