cmake_minimum_required(VERSION 3.18)   # OSQP v1.0.0 needs 3.18

project(RobotCoreMPC LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# lets DreamSim link the static libs into its shared library
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# writes build/compile_commands.json for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# on when jetson-nano/ is the top-level project, off under DreamSim's add_subdirectory, the default for the options below
# CMAKE_SOURCE_DIR check instead of PROJECT_IS_TOP_LEVEL, which needs cmake 3.21
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(_robotcore_top_level ON)
else()
    set(_robotcore_top_level OFF)
endif()

# matches the old Makefile (-O2, Eigen asserts still on) when no build type is given
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES AND NOT MSVC)
    add_compile_options(-O2)
endif()

# use ccache when available to speed up incremental Nano builds
# ccache skips files built with a GCC precompiled header unless this sloppiness is set
find_program(ROBOTCORE_CCACHE_PROGRAM ccache)
if(ROBOTCORE_CCACHE_PROGRAM)
    set(_robotcore_ccache "${CMAKE_COMMAND}" -E env
        "CCACHE_SLOPPINESS=pch_defines,time_macros" "${ROBOTCORE_CCACHE_PROGRAM}")
    set(CMAKE_C_COMPILER_LAUNCHER ${_robotcore_ccache})
    set(CMAKE_CXX_COMPILER_LAUNCHER ${_robotcore_ccache})
endif()

# The Eigen stack limit (#301) is set PUBLIC on robotcore_mpc and robotcore_ekf below, so it
# reaches every target that uses Eigen, including DreamSim through add_subdirectory
option(ROBOTCORE_USE_PCH "Precompile Eigen/Dense on EKF and MPC targets to speed up builds" ON)

# - - - - - - - - - - - - - - [ROBOT] - - - - - - - - - - - - - -
# which robot's constants the build uses (the ROBOT_15IN blocks in shared/include/config/constants/), -DROBOTCORE_ROBOT=24 for the 24 in bot
# every robotcore library links robotcore_robot PUBLIC, so lidar-bench and DreamSim build for the same robot
set(ROBOTCORE_ROBOT 15 CACHE STRING "Robot the build is for, its size in inches: 15 or 24")
set_property(CACHE ROBOTCORE_ROBOT PROPERTY STRINGS 15 24)
if(NOT ROBOTCORE_ROBOT MATCHES "^(15|24)$")
    message(FATAL_ERROR "ROBOTCORE_ROBOT is ${ROBOTCORE_ROBOT}, it has to be 15 or 24")
endif()
message(STATUS "Robot-Core builds for the ${ROBOTCORE_ROBOT} in bot")
add_library(robotcore_robot INTERFACE)
target_compile_definitions(robotcore_robot INTERFACE ROBOT_${ROBOTCORE_ROBOT}IN)
# the robot's JerryIO path file is read from shared/26-27-paths in this checkout (NANO_PATH_FILE)
get_filename_component(ROBOTCORE_PATHS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../shared/26-27-paths ABSOLUTE)
target_compile_definitions(robotcore_robot INTERFACE ROBOTCORE_PATHS_DIR="${ROBOTCORE_PATHS_DIR}")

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

# - - - - - - - - - - - - - - [YAML-CPP] - - - - - - - - - - - - - -
# yaml-cpp from the pinned submodule, for StaticLayer and field_map_tool
if(NOT EXISTS ${EXTERNAL}/yaml-cpp/CMakeLists.txt)
    message(FATAL_ERROR "yaml-cpp submodule missing. Run: git submodule update --init --recursive")
endif()
set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
set(YAML_CPP_INSTALL OFF CACHE BOOL "" FORCE)
# if the parent project already has a yaml-cpp target, use that one
if(NOT TARGET yaml-cpp)
    add_subdirectory(${EXTERNAL}/yaml-cpp ${CMAKE_CURRENT_BINARY_DIR}/yaml-cpp EXCLUDE_FROM_ALL)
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
target_link_libraries(robotcore_mpc PUBLIC osqpstatic robotcore_robot)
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
# portable: Eigen, yaml-cpp (static map) and std, so the simulator and tests can link it too
add_library(robotcore_lidar STATIC
    src/perception/lidar/adaptiveThreshold.cpp
    src/perception/lidar/poseBuffer.cpp
    src/perception/lidar/deskew.cpp
    src/perception/lidar/voxelDownsample.cpp
    src/perception/lidar/lidarExtrinsics.cpp
    src/perception/lidar/icp.cpp
    src/perception/lidar/lidarPipeline.cpp
    src/mapping/staticLayer.cpp
    src/mapping/dynamicLayer.cpp
)
target_include_directories(robotcore_lidar PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../shared/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/eigen/include
)

# - - - - - - - - - - - - - - [FIELD MAP TOOL] - - - - - - - - - - - - - -
# host only: builds the 3D field map StaticLayer loads from the field CAD, see common-utils/field-map
# off under DreamSim, and left out of a plain build, so only `--target field_map_tool` builds it
option(ROBOTCORE_BUILD_FIELD_MAP_TOOL "Build field_map_tool, the host-only field CAD slicer" ${_robotcore_top_level})
if(ROBOTCORE_BUILD_FIELD_MAP_TOOL)
    set(FIELD_MAP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../common-utils/field-map)

    add_library(robotcore_field_map STATIC EXCLUDE_FROM_ALL
        ${FIELD_MAP_DIR}/src/slicer.cpp
        ${FIELD_MAP_DIR}/src/io.cpp
    )
    target_include_directories(robotcore_field_map PUBLIC
        ${FIELD_MAP_DIR}/include
    )
    target_link_libraries(robotcore_field_map PRIVATE yaml-cpp)
    target_link_libraries(robotcore_field_map PUBLIC robotcore_robot)

    add_executable(field_map_tool EXCLUDE_FROM_ALL
        ${FIELD_MAP_DIR}/src/main.cpp
    )
    target_include_directories(field_map_tool PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../shared/include
    )
    target_link_libraries(field_map_tool PRIVATE robotcore_field_map)
endif()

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
target_link_libraries(robotcore_ekf PUBLIC Threads::Threads robotcore_robot)
# g++ older than 9 keeps std::filesystem in its own library, the Nano needs g++ 8 (g++ 7 has no <filesystem>)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9)
    target_link_libraries(robotcore_ekf PUBLIC stdc++fs)
endif()

# - - - - - - - - - - - - - - [MOCK EKF] - - - - - - - - - - - - - -
# MockEkf for the LiDAR tests and the simulator, kept out of robotcore_ekf so the robot's programs don't link it
add_library(robotcore_ekf_mock STATIC
    src/localization/ekf/mockEkf.cpp
)
target_compile_definitions(robotcore_ekf_mock PRIVATE __jetson_nano__)
target_link_libraries(robotcore_ekf_mock PUBLIC robotcore_ekf)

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

# deskew uses se2 from the EKF core
target_link_libraries(robotcore_lidar PUBLIC robotcore_ekf)
target_link_libraries(robotcore_lidar PRIVATE yaml-cpp)

# - - - - - - - - - - - - - - [NANO EXECUTABLE] - - - - - - - - - - - - - -
# only built when jetson-nano/ is the top-level project (DreamSim's add_subdirectory skips it)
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
        src/perception/lidar/lidarLocalization.cpp
        src/tuning/tuningRunner.cpp
        src/tuning/tuningRoutines.cpp
        ../shared/src/protocol/serialProtocol.cpp
    )
    target_compile_definitions(MPCController PRIVATE __jetson_nano__)
    # robotcore_lidar holds the LiDAR pipeline main.cpp uses, built with or without the SDK driver
    target_link_libraries(MPCController PRIVATE robotcore_mpc robotcore_ekf robotcore_lidar Threads::Threads m)

    # IMU heading scale check by hand (#193), reads the BNO085 without the brain
    add_executable(imu_turns
        ${CMAKE_CURRENT_SOURCE_DIR}/../common-utils/imu/imuTurns.cpp
        src/utils/helpers.cpp
        src/localization/imu/bno085.cpp
        src/localization/imu/imuClockSync.cpp
    )
    target_compile_definitions(imu_turns PRIVATE __jetson_nano__)
    target_link_libraries(imu_turns PRIVATE robotcore_ekf Threads::Threads m)

    # tracking wheel and drive IME check by hand (#193), opens the brain link with the brain disabled
    add_executable(wheel_check
        ${CMAKE_CURRENT_SOURCE_DIR}/../common-utils/link/wheelCheck.cpp
        src/utils/helpers.cpp
        src/link/serial.cpp
        src/link/serialProtocol.cpp
        ../shared/src/protocol/serialProtocol.cpp
    )
    target_compile_definitions(wheel_check PRIVATE __jetson_nano__)
    target_link_libraries(wheel_check PRIVATE robotcore_ekf Threads::Threads m)
endif()

# - - - - - - - - - - - - - - [LIDAR SDK DRIVER] - - - - - - - - - - - - - -
# Default off when included by DreamSim, on for standalone Nano builds.
option(ROBOTCORE_BUILD_LIDAR_DRIVER
        "Build the Slamtec SDK LiDAR driver" ${_robotcore_top_level})

# The SDK is needed only on supported host platforms when requested.
if((WIN32 OR CMAKE_SYSTEM_NAME STREQUAL "Linux")
        AND ROBOTCORE_BUILD_LIDAR_DRIVER)

    find_package(Threads REQUIRED)

    set(SLAMTEC_SDK_ROOT
            "${EXTERNAL}/rplidar_sdk"
            CACHE PATH "Slamtec rplidar_sdk root"
    )

    if(NOT EXISTS "${SLAMTEC_SDK_ROOT}/sdk/include/sl_lidar.h")
        message(FATAL_ERROR
                "Slamtec SDK missing. Run: git submodule update --init --recursive"
        )
    endif()

    find_package(Git REQUIRED)
    set(SLAMTEC_SDK_PATCH "${EXTERNAL}/patches/rplidar_sdk-empty-queue.patch")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${SLAMTEC_SDK_PATCH}")
    # Older builds patched the checkout in place. Use committed sources even
    # when those edits are still present. Also support clean SDK exports.
    set(sdk_build "${CMAKE_CURRENT_BINARY_DIR}/rplidar_sdk")
    file(MAKE_DIRECTORY "${sdk_build}")
    if(EXISTS "${SLAMTEC_SDK_ROOT}/.git")
        execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${SLAMTEC_SDK_ROOT}"
                archive --format=tar --output=${sdk_build}/sdk.tar HEAD sdk
                RESULT_VARIABLE archive_result)
        if(archive_result)
            message(FATAL_ERROR "Cannot export the checked-out Slamtec SDK revision")
        endif()
        file(ARCHIVE_EXTRACT INPUT "${sdk_build}/sdk.tar" DESTINATION "${sdk_build}")
    else()
        file(COPY "${SLAMTEC_SDK_ROOT}/sdk" DESTINATION "${sdk_build}")
    endif()
    set(SLAMTEC_SDK_ROOT "${sdk_build}")
    # Git otherwise silently skips SDK paths when the build is inside Robot-Core.
    execute_process(COMMAND "${CMAKE_COMMAND}" -E env
            "GIT_CEILING_DIRECTORIES=${CMAKE_CURRENT_BINARY_DIR}"
            "${GIT_EXECUTABLE}" apply --no-index "${SLAMTEC_SDK_PATCH}"
            WORKING_DIRECTORY "${sdk_build}" RESULT_VARIABLE patch_result)
    if(patch_result)
        message(FATAL_ERROR "Cannot patch SDK build copy. Check the pinned SDK revision and use a clean SDK export.")
    endif()

    set(SLAMTEC_SDK_SOURCES
            "${SLAMTEC_SDK_ROOT}/sdk/src/sl_lidar_driver.cpp"
            "${SLAMTEC_SDK_ROOT}/sdk/src/hal/thread.cpp"
            "${SLAMTEC_SDK_ROOT}/sdk/src/sl_crc.cpp"
            "${SLAMTEC_SDK_ROOT}/sdk/src/sl_serial_channel.cpp"
            "${SLAMTEC_SDK_ROOT}/sdk/src/sl_lidarprotocol_codec.cpp"
            "${SLAMTEC_SDK_ROOT}/sdk/src/sl_async_transceiver.cpp"
            "${SLAMTEC_SDK_ROOT}/sdk/src/sl_tcp_channel.cpp"
            "${SLAMTEC_SDK_ROOT}/sdk/src/sl_udp_channel.cpp"
    )

    file(GLOB_RECURSE SLAMTEC_SDK_UNPACKERS
            CONFIGURE_DEPENDS
            "${SLAMTEC_SDK_ROOT}/sdk/src/dataunpacker/*.cpp"
    )

    if(WIN32)
        set(_slamtec_platform_dir
                "${SLAMTEC_SDK_ROOT}/sdk/src/arch/win32"
        )
    else()
        set(_slamtec_platform_dir
                "${SLAMTEC_SDK_ROOT}/sdk/src/arch/linux"
        )
    endif()

    set(SLAMTEC_SDK_PLATFORM_SOURCES
            "${_slamtec_platform_dir}/net_serial.cpp"
            "${_slamtec_platform_dir}/net_socket.cpp"
            "${_slamtec_platform_dir}/timer.cpp"
    )

    add_library(slamtec_lidar_sdk STATIC
            ${SLAMTEC_SDK_SOURCES}
            ${SLAMTEC_SDK_UNPACKERS}
            ${SLAMTEC_SDK_PLATFORM_SOURCES}
    )

    target_include_directories(slamtec_lidar_sdk PUBLIC
            "${SLAMTEC_SDK_ROOT}/sdk/include"
    )

    target_include_directories(slamtec_lidar_sdk PRIVATE
            "${SLAMTEC_SDK_ROOT}/sdk/src"
            "${SLAMTEC_SDK_ROOT}/sdk/src/dataunpacker"
            "${SLAMTEC_SDK_ROOT}/sdk/src/dataunpacker/unpacker"
    )

    target_link_libraries(slamtec_lidar_sdk PUBLIC
            Threads::Threads
    )

    if(WIN32)
        target_link_libraries(slamtec_lidar_sdk PUBLIC ws2_32)
        target_compile_definitions(slamtec_lidar_sdk PRIVATE WIN32)
    endif()

    add_library(robotcore_lidar_driver STATIC
            src/perception/lidar/lidarDriver.cpp
    )

    target_include_directories(robotcore_lidar_driver PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}/include"
            "${CMAKE_CURRENT_SOURCE_DIR}/../shared/include"
    )

    target_link_libraries(robotcore_lidar_driver PUBLIC
            robotcore_lidar
            slamtec_lidar_sdk
            Threads::Threads
    )

    if(TARGET MPCController)
        target_link_libraries(MPCController PRIVATE robotcore_lidar_driver)
        # lidarLocalization.cpp only starts the LiDARs when the driver is built
        target_compile_definitions(MPCController PRIVATE ROBOTCORE_HAVE_LIDAR_DRIVER)
    endif()

    # Nano-only code (UART counters, SCHED_FIFO) is guarded by __jetson_nano__
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_compile_definitions(robotcore_lidar_driver PRIVATE __jetson_nano__)
    endif()
endif()
