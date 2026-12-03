cmake_minimum_required(VERSION 3.28)

project(MineFlight LANGUAGES C CXX)

set(CMAKE_CXX_EXTENSIONS OFF)
set(MINE_FLIGHT_RUNTIME_ASSET_ROOT "${PROJECT_BINARY_DIR}" CACHE STRING
    "Root containing engine and game assets at runtime")

if(MSVC)
    set(MINE_FLIGHT_DEBUG_OPTIMIZATION "$<$<CONFIG:Debug>:/O2;/Ob2>")
    # MSVC cannot combine optimization with /RTC. Keep the original flags for
    # unrelated targets and use the filtered flags only where needed.
    string(REGEX REPLACE "(^|[ \t])[-/]RTC[1csu]+" "" MINE_FLIGHT_MSVC_DEBUG_WITHOUT_RTC
           "${CMAKE_CXX_FLAGS_DEBUG}")
else()
    set(MINE_FLIGHT_DEBUG_OPTIMIZATION "$<$<CONFIG:Debug>:-O2>")
endif()

set(MINE_FLIGHT_PLATFORM "auto" CACHE STRING
    "Linux display backend: auto (Wayland when a compositor is reachable, else X11), wayland or x11")
set_property(CACHE MINE_FLIGHT_PLATFORM PROPERTY STRINGS auto wayland x11)
if(NOT MINE_FLIGHT_PLATFORM MATCHES "^(auto|wayland|x11)$")
    message(FATAL_ERROR "MINE_FLIGHT_PLATFORM must be auto, wayland or x11, not '${MINE_FLIGHT_PLATFORM}'")
endif()

option(MINE_FLIGHT_OPTIMIZE_DESTRUCTION_IN_DEBUG "Optimize crash and particle hot paths in Debug builds" ON)

function(mine_flight_optimize_debug_sources)
    set_source_files_properties(${ARGN} PROPERTIES COMPILE_OPTIONS "${MINE_FLIGHT_DEBUG_OPTIMIZATION}")
    if(MSVC AND CMAKE_GENERATOR MATCHES "^Visual Studio")
        set_source_files_properties(${ARGN} PROPERTIES
            VS_SETTINGS "$<$<CONFIG:Debug>:BasicRuntimeChecks=Default>")
    elseif(MSVC)
        # Other MSVC generators use one set of configuration flags per target.
        set(CMAKE_CXX_FLAGS_DEBUG "${MINE_FLIGHT_MSVC_DEBUG_WITHOUT_RTC}" PARENT_SCOPE)
    endif()
endfunction()

include(cmake/Dependencies.cmake)
include(CTest)

add_subdirectory(engine)
add_subdirectory(game)

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
