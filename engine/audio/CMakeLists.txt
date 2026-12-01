include(FetchContent)
find_package(Threads REQUIRED)

FetchContent_Declare(miniaudio
    URL https://codeload.github.com/mackron/miniaudio/tar.gz/refs/tags/0.11.23
    URL_HASH SHA256=1062155cc5882b55c48cb37f57a4dc783669e83ae0838535c62b206eeb1587a6
    SOURCE_SUBDIR cmake/unused
)
FetchContent_MakeAvailable(miniaudio)

add_library(engine-audio STATIC EXCLUDE_FROM_ALL
    audio_mixer.cpp
    "${miniaudio_SOURCE_DIR}/miniaudio.c"
)
target_compile_features(engine-audio PUBLIC cxx_std_20)
target_include_directories(engine-audio PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_include_directories(engine-audio SYSTEM PRIVATE "${miniaudio_SOURCE_DIR}")
target_link_libraries(engine-audio PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
if(UNIX AND NOT APPLE)
    target_link_libraries(engine-audio PRIVATE m)
endif()
