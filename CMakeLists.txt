cmake_minimum_required(VERSION 3.15)
project(rendezvous_visualizer CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (EMSCRIPTEN AND NOT PLATFORM STREQUAL "Web")
    message(FATAL_ERROR
        "Emscripten is active but PLATFORM is not Web. "
        "Reconfigure with -DPLATFORM=Web (or: emcmake cmake --preset web).")
endif()

# --- raylib (fetched automatically, no manual install needed) ---
include(FetchContent)
FetchContent_Declare(
    raylib
    URL https://github.com/raysan5/raylib/archive/refs/tags/5.5.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(raylib)

# --- the visualizer ---
add_executable(rendezvous
    src/main.cpp
)
target_include_directories(rendezvous PRIVATE src)
target_link_libraries(rendezvous PRIVATE raylib)

# Web: emscripten_set_main_loop (no ASYNCIFY). Produces index.html + index.js + index.wasm.
if (PLATFORM STREQUAL "Web")
    set_target_properties(rendezvous PROPERTIES
        OUTPUT_NAME "index"
        SUFFIX ".html"
    )
    target_link_options(rendezvous PRIVATE
        "SHELL:-sALLOW_MEMORY_GROWTH=1"
        "SHELL:-sINITIAL_MEMORY=67108864"
        "SHELL:-sSTACK_SIZE=1048576"
        "SHELL:-sWASM=1"
        "SHELL:-sMINIFY_HTML=0"
        "SHELL:-sENVIRONMENT=web"
        "SHELL:--shell-file ${CMAKE_SOURCE_DIR}/web/shell.html"
    )
endif()

# --- headless mission-logic test (no graphics, native builds only) ---
if (NOT PLATFORM STREQUAL "Web")
    add_executable(mission_test
        test/test_mission.cpp
    )
    target_include_directories(mission_test PRIVATE src)
endif()
