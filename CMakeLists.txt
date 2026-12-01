cmake_minimum_required(VERSION 3.28)

project(MineFlight LANGUAGES C CXX)

set(CMAKE_CXX_EXTENSIONS OFF)

include(cmake/Dependencies.cmake)
include(CTest)

add_subdirectory(engine)
add_subdirectory(game)

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
