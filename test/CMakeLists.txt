cmake_minimum_required(VERSION 3.16)
project(railways_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_executable(test_track_geometry
    test_track_geometry.c
    ../main/kalman_1d.c
    ../main/track_geometry.c
)

target_include_directories(test_track_geometry PRIVATE ../main)
target_compile_options(test_track_geometry PRIVATE -Wall -Wextra -Werror -Wshadow -Wconversion)
if(UNIX)
    target_link_libraries(test_track_geometry PRIVATE m)
endif()

enable_testing()
add_test(NAME TrackGeometryHostTests COMMAND test_track_geometry)
