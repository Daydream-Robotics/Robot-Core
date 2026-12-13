cmake_minimum_required(VERSION 3.16)
project(lidar_bench CXX)

# LiDAR bench tools: lidar_record (Nano, needs the sensor) and lidar_bench (desktop, works on recorded runs).
# Both build against a Robot-Core checkout on a LiDAR branch (dev/LiDAR or a branch off it), see README.md

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(ROBOTCORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." CACHE PATH "Robot-Core checkout on a LiDAR branch, this one by default")
if(NOT EXISTS "${ROBOTCORE_DIR}/jetson-nano/include/mapping/staticLayer.hpp")
    message(FATAL_ERROR "ROBOTCORE_DIR (${ROBOTCORE_DIR}) isn't a LiDAR-branch checkout, see README.md")
endif()

# the recorder needs the Slamtec SDK driver, the bench doesn't
option(LIDAR_BENCH_RECORDER "Build lidar_record (needs the Slamtec SDK submodule)" ON)
set(ROBOTCORE_BUILD_LIDAR_DRIVER ${LIDAR_BENCH_RECORDER} CACHE BOOL "" FORCE)
set(ROBOTCORE_BUILD_FIELD_MAP_TOOL OFF CACHE BOOL "" FORCE)

# Robot-Core's Nano libraries, only the targets linked below get built
add_subdirectory(${ROBOTCORE_DIR}/jetson-nano robotcore EXCLUDE_FROM_ALL)

add_library(lidar_bench_common STATIC src/runFiles.cpp)
target_include_directories(lidar_bench_common PUBLIC src)

add_executable(lidar_bench
    src/bench.cpp
    src/benchCommon.cpp
    src/benchHealth.cpp
    src/benchWall.cpp
    src/benchIcp.cpp
    src/benchMotion.cpp
    src/benchOdom.cpp
    src/benchSetup.cpp
)
target_link_libraries(lidar_bench PRIVATE lidar_bench_common robotcore_lidar)
target_compile_definitions(lidar_bench PRIVATE
    LIDAR_BENCH_DEFAULT_MAP="${ROBOTCORE_DIR}/jetson-nano/config/field_3d_2026_2027.yaml")

if(LIDAR_BENCH_RECORDER)
    add_executable(lidar_record src/record.cpp)
    target_link_libraries(lidar_record PRIVATE lidar_bench_common robotcore_lidar_driver)
    # g++ older than 9 keeps std::filesystem in its own library
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9)
        target_link_libraries(lidar_record PRIVATE stdc++fs)
    endif()
endif()
