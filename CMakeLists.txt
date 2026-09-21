cmake_minimum_required(VERSION 3.15)
project(rendezvous_visualizer CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- raylib (fetched automatically, no manual install needed) ---
include(FetchContent)
FetchContent_Declare(
    raylib
    URL https://github.com/raysan5/raylib/archive/refs/tags/5.5.tar.gz
)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(raylib)

# --- the visualizer ---
add_executable(rendezvous
    src/main.cpp
)
target_include_directories(rendezvous PRIVATE src)
target_link_libraries(rendezvous PRIVATE raylib)

# --- headless mission-logic test (no graphics, runs anywhere) ---
add_executable(mission_test
    test/test_mission.cpp
)
target_include_directories(mission_test PRIVATE src)
