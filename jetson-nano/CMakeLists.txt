cmake_minimum_required(VERSION 3.18)   # OSQP v1.0.0 needs 3.18

project(RobotCoreMPC LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# lets DreamSim link the static libs into its shared library
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# writes build/compile_commands.json for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# matches the old Makefile (-O2, Eigen asserts still on) when no build type is given
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES AND NOT MSVC)
    add_compile_options(-O2)
endif()

# use ccache when available to speed up incremental Nano builds
find_program(ROBOTCORE_CCACHE_PROGRAM ccache)
if(ROBOTCORE_CCACHE_PROGRAM)
    set(CMAKE_C_COMPILER_LAUNCHER "${ROBOTCORE_CCACHE_PROGRAM}")
    set(CMAKE_CXX_COMPILER_LAUNCHER "${ROBOTCORE_CCACHE_PROGRAM}")
endif()

# match the MPC's Eigen stack limit across every TU so Eigen inline thresholds agree (#301)
add_compile_definitions(EIGEN_STACK_ALLOCATION_LIMIT=1048576)
option(ROBOTCORE_USE_PCH "Precompile Eigen/Dense on EKF and MPC targets to speed up builds" ON)

# - - - - - - - - - - - - - - [OSQP] - - - - - - - - - - - - - -
# both pinned as git submodules; run `git submodule update --init` after cloning
set(EXTERNAL ${CMAKE_CURRENT_SOURCE_DIR}/external)
if(NOT EXISTS ${EXTERNAL}/osqp/CMakeLists.txt OR NOT EXISTS ${EXTERNAL}/qdldl/CMakeLists.txt)
    message(FATAL_ERROR "OSQP submodules missing. Run: git submodule update --init --recursive")
endif()

# OSQP would download QDLDL at configure time; use the pinned submodule instead
set(FETCHCONTENT_SOURCE_DIR_QDLDL ${EXTERNAL}/qdldl CACHE PATH "" FORCE)

# static lib only, same config as the old prebuilt one (double, 64-bit ints)
set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_STATIC_LIB ON  CACHE BOOL "" FORCE)
set(OSQP_BUILD_DEMO_EXE   OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_UNITTESTS  OFF CACHE BOOL "" FORCE)
set(OSQP_USE_FLOAT        OFF CACHE BOOL "" FORCE)
set(OSQP_USE_LONG         ON  CACHE BOOL "" FORCE)
# OSQP's C sources stay out of compile_commands.json, so clangd infers flags for our headers from our C++ files only
set(CMAKE_EXPORT_COMPILE_COMMANDS OFF)
add_subdirectory(${EXTERNAL}/osqp ${CMAKE_CURRENT_BINARY_DIR}/osqp EXCLUDE_FROM_ALL)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# QDLDL's CMakeLists forces export back on, so turn it off on its target, otherwise our headers infer flags from qdldl.c
if(TARGET qdldlobject)
    set_target_properties(qdldlobject PROPERTIES EXPORT_COMPILE_COMMANDS OFF)
endif()

# - - - - - - - - - - - - - - [MPC CORE] - - - - - - - - - - - - - -
# portable: Eigen + OSQP + std only. This is what DreamSim links.
add_library(robotcore_mpc STATIC
    src/motion/control/mpc.cpp
    src/motion/pathing/arclengthSplining.cpp
    src/motion/pathing/paths.cpp
    src/motion/control/mpcReference.cpp
    src/motion/control/velocityProfile.cpp
)
target_include_directories(robotcore_mpc PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../shared/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/eigen/include
)
target_link_libraries(robotcore_mpc PUBLIC osqpstatic)
target_compile_definitions(robotcore_mpc PUBLIC EIGEN_STACK_ALLOCATION_LIMIT=1048576)
if(ROBOTCORE_USE_PCH)
    target_precompile_headers(robotcore_mpc PRIVATE <Eigen/Dense>)
endif()
if(MSVC)
    target_compile_options(robotcore_mpc PRIVATE /bigobj)
    # MSVC only defines M_PI with _USE_MATH_DEFINES (public: the MPC headers use it too)
    target_compile_definitions(robotcore_mpc PUBLIC _USE_MATH_DEFINES)
endif()

# - - - - - - - - - - - - - - [LIDAR CORE] - - - - - - - - - - - - - -
# portable: Eigen + std only, so the simulator and tests can link it too
add_library(robotcore_lidar STATIC
    src/perception/lidar/adaptiveThreshold.cpp
)
target_include_directories(robotcore_lidar PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../shared/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/eigen/include
)

# - - - - - - - - - - - - - - [EKF CORE] - - - - - - - - - - - - - -
# Eigen + std + Threads; __jetson_nano__ is needed only for SerialLink::Sample in odomInputs and logging
find_package(Threads REQUIRED)
add_library(robotcore_ekf STATIC
    src/localization/ekf/se2.cpp
    src/localization/ekf/odomEkf.cpp
    src/localization/ekf/fullEkf.cpp
    src/localization/ekf/dualEkf.cpp
    src/localization/ekf/odomInputs.cpp
    src/localization/ekf/log/ekfLog.cpp
    src/localization/ekf/log/ekfLogReader.cpp
    src/localization/ekf/log/ekfReplay.cpp
    src/localization/ekf/log/ekfConsistency.cpp
)
# OdomInputs and the EKF log use SerialLink::Sample (the Nano side of the link)
target_compile_definitions(robotcore_ekf PRIVATE __jetson_nano__)
target_compile_definitions(robotcore_ekf PUBLIC EIGEN_STACK_ALLOCATION_LIMIT=1048576)
if(ROBOTCORE_USE_PCH)
    target_precompile_headers(robotcore_ekf PRIVATE <Eigen/Dense>)
endif()
target_include_directories(robotcore_ekf PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../shared/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/eigen/include
)
target_link_libraries(robotcore_ekf PUBLIC Threads::Threads)
# g++ older than 9 keeps std::filesystem in its own library, the Nano needs g++ 8 (g++ 7 has no <filesystem>)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9)
    target_link_libraries(robotcore_ekf PUBLIC stdc++fs)
endif()

# - - - - - - - - - - - - - - [EKF REPLAY TOOL] - - - - - - - - - - - - - -
# laptop tool for Phase E (#192): replays an EKF log and reports NIS and NEES, no serial port or IMU needed
option(ROBOTCORE_BUILD_EKF_REPLAY "Build the ekf_replay tool" ON)
if(ROBOTCORE_BUILD_EKF_REPLAY)
    add_executable(ekf_replay ${CMAKE_CURRENT_SOURCE_DIR}/../common-utils/ekf/ekfReplay.cpp)
    # the log format uses SerialLink::Sample, the Nano side of the link
    target_compile_definitions(ekf_replay PRIVATE __jetson_nano__)
    target_link_libraries(ekf_replay PRIVATE robotcore_ekf)

    # laptop tools for Phase E tuning (#193): fits for the tuning routines and the main_ekf_ noise sweep
    add_executable(ekf_calib ${CMAKE_CURRENT_SOURCE_DIR}/../common-utils/ekf/ekfCalib.cpp)
    target_compile_definitions(ekf_calib PRIVATE __jetson_nano__)
    target_link_libraries(ekf_calib PRIVATE robotcore_ekf)

    add_executable(ekf_sweep ${CMAKE_CURRENT_SOURCE_DIR}/../common-utils/ekf/ekfSweep.cpp)
    target_compile_definitions(ekf_sweep PRIVATE __jetson_nano__)
    target_link_libraries(ekf_sweep PRIVATE robotcore_ekf)
endif()

# - - - - - - - - - - - - - - [NANO EXECUTABLE] - - - - - - - - - - - - - -
# only built when jetson-nano/ is the top-level project (DreamSim's add_subdirectory skips it)
# CMAKE_SOURCE_DIR check instead of PROJECT_IS_TOP_LEVEL, which needs cmake 3.21
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(_robotcore_top_level ON)
else()
    set(_robotcore_top_level OFF)
endif()
option(ROBOTCORE_BUILD_NANO_EXE "Build the Nano's MPCController program (MPC over the brain link)" ${_robotcore_top_level})

# serial link to the brain uses termios + /dev/ttyACM, so Linux (the Nano) only
if(ROBOTCORE_BUILD_NANO_EXE AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(Threads REQUIRED)
    add_executable(MPCController
        src/main.cpp
        src/autonomous/autonomous.cpp
        src/autonomous/mechanisms.cpp
        src/autonomous/routine.cpp
        src/motion/pathFollower.cpp
        src/utils/helpers.cpp
        src/link/serial.cpp
        src/link/serialProtocol.cpp
        src/localization/imu/bno085.cpp
        src/localization/imu/imuClockSync.cpp
        src/localization/ekf/ekfLoop.cpp
        src/tuning/tuningRunner.cpp
        src/tuning/tuningRoutines.cpp
        ../shared/src/protocol/serialProtocol.cpp
    )
    target_compile_definitions(MPCController PRIVATE __jetson_nano__)
    target_link_libraries(MPCController PRIVATE robotcore_mpc robotcore_ekf Threads::Threads m)

    # IMU heading scale check by hand (#193), reads the BNO085 without the brain
    add_executable(imu_turns
        ${CMAKE_CURRENT_SOURCE_DIR}/../common-utils/imu/imuTurns.cpp
        src/utils/helpers.cpp
        src/localization/imu/bno085.cpp
        src/localization/imu/imuClockSync.cpp
    )
    target_compile_definitions(imu_turns PRIVATE __jetson_nano__)
    target_link_libraries(imu_turns PRIVATE robotcore_ekf Threads::Threads m)
endif()
