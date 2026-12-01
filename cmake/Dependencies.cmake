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
FetchContent_MakeAvailable(entt)

option(MINE_FLIGHT_OPTIMIZE_JOLT_IN_DEBUG "Optimize Jolt in Debug builds" ON)
if(MINE_FLIGHT_OPTIMIZE_JOLT_IN_DEBUG AND MSVC)
    set(_jolt_saved_debug_flags "${CMAKE_CXX_FLAGS_DEBUG}")
    set(CMAKE_CXX_FLAGS_DEBUG "${MINE_FLIGHT_MSVC_DEBUG_WITHOUT_RTC}")
endif()
FetchContent_MakeAvailable(joltphysics)
if(MINE_FLIGHT_OPTIMIZE_JOLT_IN_DEBUG AND MSVC)
    set(CMAKE_CXX_FLAGS_DEBUG "${_jolt_saved_debug_flags}")
    unset(_jolt_saved_debug_flags)
endif()

add_library(glad STATIC "${PROJECT_SOURCE_DIR}/vendor/glad/src/gl.c")
target_include_directories(glad SYSTEM PUBLIC "${PROJECT_SOURCE_DIR}/vendor/glad/include")
target_compile_features(glad PRIVATE c_std_99)


# An unoptimized Jolt makes every crash rebuild stall for tens of milliseconds.
# Debug builds still keep symbols for our own code; set this OFF to step into Jolt.
if(MINE_FLIGHT_OPTIMIZE_JOLT_IN_DEBUG)
    target_compile_options(Jolt PRIVATE "${MINE_FLIGHT_DEBUG_OPTIMIZATION}")
endif()
