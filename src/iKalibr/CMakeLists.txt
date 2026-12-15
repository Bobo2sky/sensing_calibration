# iKalibr: Unified Targetless Spatiotemporal Calibration Framework
# Copyright 2024, the School of Geodesy and Geomatics (SGG), Wuhan University, China
# https://github.com/Unsigned-Long/iKalibr.git
#
# Author: Shuolong Chen (shlchen@whu.edu.cn)
# GitHub: https://github.com/Unsigned-Long
#  ORCID: 0000-0002-5283-9057
#
# ROS2 Humble port, packaging layer (layer 1 of 4): catkin -> ament_cmake.
# ROS1-only sources are compile-excluded ('IKALIBR_ROS2' guards keep the original
# code present for the master branch); the tool executables are opt-in
# ('IKALIBR_ENABLE_TOOLS', default OFF). See PORTING.md.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * The names of its contributors can not be
#   used to endorse or promote products derived from this software without
#   specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

cmake_minimum_required(VERSION 3.16)
project(ikalibr)

set(USE_CMAKE_UNITY_BUILD ON CACHE STRINGS "whether use 'CMAKE_UNITY_BUILD' in building")

if (${CMAKE_VERSION} VERSION_GREATER_EQUAL "3.16" AND USE_CMAKE_UNITY_BUILD)
    set(CMAKE_UNITY_BUILD ON)
    message(STATUS "use 'CMAKE_UNITY_BUILD' in building!")
else ()
    message(STATUS "do not use 'CMAKE_UNITY_BUILD' in building!")
endif ()

add_compile_options(-std=c++17)
set(CMAKE_BUILD_TYPE "RELEASE")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}  -Wall   -O3")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall   -O3")
set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -march=native")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -march=native")

if (NOT DEFINED CMAKE_SUPPRESS_DEVELOPER_WARNINGS)
    set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "No dev warnings")
endif ()

# -------------------
# ROS2 port switches
# -------------------
# ROS1-only code paths are kept in the sources behind '#ifndef IKALIBR_ROS2'
# (see PORTING.md); this build defines the macro so they are compile-excluded.
add_definitions(-DIKALIBR_ROS2)
# [ROS2 port, layer 1] the ROS2 'pcl_conversions' header pulls in all of
# rclcpp (and its rcl/rmw/rcutils dependency closure); link the ament target
# globally so every library below compiles against the full include closure
# (the message/entry layer needs rclcpp anyway)
link_libraries(rclcpp::rclcpp)
# [ROS2 port, layer 3] the sensor data loaders and the read layer deserialize
# 'sensor_msgs' messages with 'rclcpp::Serialization', which needs the message
# typesupport libraries at link time (the ament aggregate target also carries the
# 'sensor_msgs' include directories)
link_libraries(sensor_msgs::sensor_msgs)

# the ROS1-era tool executables (bag_merge, imgs_to_bag, raw_inertial_to_bag, ...)
# and the non-free 'learn' demo: opt-in only, they still use ROS1 APIs.
option(IKALIBR_ENABLE_TOOLS "Build the ROS1-era tool executables ('bag_merge' etc.)" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(fmt REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage_mcap REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(ament_index_cpp REQUIRED)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)

# vendored third-party libraries (built by 'build_thirdparty.sh', see readme.md)
set(tiny-viewer_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ctraj/thirdparty/tiny-viewer-install/lib/cmake/tiny-viewer)
find_package(tiny-viewer)
set(ctraj_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ctraj-install/lib/cmake/ctraj)
find_package(ctraj)
set(ufomap_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ufomap-install/lib/cmake/ufomap)
find_package(ufomap)
set(ufomap_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ufomap-install/include)
include_directories(${ufomap_INCLUDE_DIR})
set(veta_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/veta-install/lib/cmake/veta)
find_package(veta)
set(opengv_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/opengv-install/lib/cmake/opengv-1.0)
find_package(opengv)

find_package(OpenMP)
if (OPENMP_FOUND)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif ()

find_package(magic_enum)
# magic_enum 0.9.6 installed header-only to /usr/local/include/magic_enum (no CMake config shipped)
include_directories(/usr/local/include/magic_enum)
# pcl_conversions (ROS2 ament package): exported include dir covers the
# 'pcl_conversions/pcl_conversions.h' include used by the sensor headers.
# Its ROS2 header pulls in 'rclcpp/rclcpp.hpp', so the rclcpp include dirs
# (which cover the whole rcl dependency closure) must be on the path too.
include_directories(${pcl_conversions_INCLUDE_DIRS})
include_directories(${rclcpp_INCLUDE_DIRS})
# magic_enum works in range of [MAGIC_ENUM_RANGE_MIN, MAGIC_ENUM_RANGE_MAX]
add_definitions(-DMAGIC_ENUM_RANGE_MIN=0)
# 1024 = 2^10
add_definitions(-DMAGIC_ENUM_RANGE_MAX=1023)
find_package(yaml-cpp)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)

#define PCL_NO_PRECOMPILE [it's very important for Custom pcl Point type]
add_definitions(-DPCL_NO_PRECOMPILE)

aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/calib CALIB_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/solver SOLVER_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/core CORE_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/sensor SENSOR_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/config CONFIG_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/viewer VIEWER_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/util UTIL_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/factor FACTOR_SRC_FILES)


## Specify additional locations of header files
## Your package locations should be listed before other locations
###################
# libikalibr_util #
###################
add_library(
        ${PROJECT_NAME}_util SHARED
        # source files
        ${UTIL_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_util PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
        ${pcl_conversions_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME}_util PUBLIC
        # thirdparty
        ctraj
        veta::veta
        # pcl (was pulled in transitively by the ROS1 catkin libraries)
        ${PCL_LIBRARIES}
        # opencv (was pulled in transitively by 'cv_bridge' under ROS1)
        ${OpenCV_LIBS}
)

#####################
# libikalibr_sensor #
#####################
add_library(
        ${PROJECT_NAME}_sensor SHARED
        # source files
        ${SENSOR_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_sensor PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME}_sensor PUBLIC
        # thirdparty
        ctraj
        veta::veta
        # pcl / opencv (see 'libikalibr_util')
        ${PCL_LIBRARIES}
        ${OpenCV_LIBS}
)

#####################
# libikalibr_config #
#####################
add_library(
        ${PROJECT_NAME}_config SHARED
        # source files
        ${CONFIG_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_config PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME}_config PUBLIC
        # thirdparty
        ctraj
        veta::veta
        # pcl / opencv (see 'libikalibr_util')
        ${PCL_LIBRARIES}
        ${OpenCV_LIBS}
        # ROS2: 'Configor::DataStream::PkgPath' resolves the package share directory
        ament_index_cpp::ament_index_cpp
)

#####################
# libikalibr_factor #
#####################
add_library(
        ${PROJECT_NAME}_factor SHARED
        # source files
        ${FACTOR_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_factor PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME}_factor PUBLIC
        # thirdparty
        ctraj
        veta::veta
        UFO::Map
        opengv
        # pcl / opencv (see 'libikalibr_util')
        ${PCL_LIBRARIES}
        ${OpenCV_LIBS}
)
######################
# precompile headers #
######################
#file(GLOB FACTOR_HEADER_FILES "${CMAKE_CURRENT_SOURCE_DIR}/include/factor/*.h"
#        "${CMAKE_CURRENT_SOURCE_DIR}/include/factor/*.hpp")
#target_precompile_headers(
#        ${PROJECT_NAME}_factor PUBLIC
#        ${FACTOR_HEADER_FILES}
#)

#####################
# libikalibr_viewer #
#####################
add_library(
        ${PROJECT_NAME}_viewer SHARED
        # source files
        ${VIEWER_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_viewer PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME}_viewer PUBLIC
        # thirdparty
        ctraj
        veta::veta
        UFO::Map
        opengv
        # pcl / opencv (see 'libikalibr_util')
        ${PCL_LIBRARIES}
        ${OpenCV_LIBS}
)
#target_precompile_headers(
#        ${PROJECT_NAME}_viewer REUSE_FROM
#        ${PROJECT_NAME}_factor
#)
###################
# libikalibr_core #
###################
add_library(
        ${PROJECT_NAME}_core SHARED
        # source files
        ${CORE_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_core PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME}_core PUBLIC
        # thirdparty
        ctraj
        veta::veta
        opengv
        UFO::Map
        # pcl / opencv (see 'libikalibr_util')
        ${PCL_LIBRARIES}
        ${OpenCV_LIBS}
)
#target_precompile_headers(
#        ${PROJECT_NAME}_core REUSE_FROM
#        ${PROJECT_NAME}_factor
#)
####################
# libikalibr_calib #
####################
add_library(
        ${PROJECT_NAME}_calib SHARED
        # source files
        ${CALIB_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_calib PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME}_calib PUBLIC
        # thirdparty
        ctraj
        veta::veta
        opengv
        # pcl / opencv (see 'libikalibr_util')
        ${PCL_LIBRARIES}
        ${OpenCV_LIBS}
        # ROS2: 'CalibDataManager::LoadCalibData' reads bags with 'rosbag2_cpp::Reader'
        rclcpp::rclcpp
        rosbag2_cpp::rosbag2_cpp
)
#target_precompile_headers(
#        ${PROJECT_NAME}_calib REUSE_FROM
#        ${PROJECT_NAME}_factor
#)
#####################
# libikalibr_solver #
#####################
add_library(
        ${PROJECT_NAME}_solver SHARED
        # source files
        ${SOLVER_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_solver PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
        ${PROJECT_NAME}_solver PUBLIC
        # thirdparty
        veta::veta
        ctraj
        opengv
        # pcl / opencv (see 'libikalibr_util')
        ${PCL_LIBRARIES}
        ${OpenCV_LIBS}
        # ROS2: 'calib_solver_common_impl.cpp' resolves the package share directory
        ament_index_cpp::ament_index_cpp
)
#target_precompile_headers(
#        ${PROJECT_NAME}_solver REUSE_FROM
#        ${PROJECT_NAME}_factor
#)

#############
# exe: prog #
#############
add_executable(
        ${PROJECT_NAME}_prog
        exe/solver/main.cpp
)

###################
# libikalibr_prog #
###################
target_include_directories(
        ${PROJECT_NAME}_prog PUBLIC
        # include
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(
        ${PROJECT_NAME}_prog PRIVATE

        # [ROS2 port, layer 1] spdlog is consumed header-only here and uses an
        # external libfmt; the shared libraries above leave the fmt symbols
        # undefined, so the executable must resolve them explicitly
        fmt::fmt

        # the dependent library is placed after the library that depends on it.
        ${PROJECT_NAME}_solver
        ${PROJECT_NAME}_calib
        ${PROJECT_NAME}_factor
        ${PROJECT_NAME}_core
        ${PROJECT_NAME}_viewer
        ${PROJECT_NAME}_sensor
        ${PROJECT_NAME}_config
        ${PROJECT_NAME}_util

        # thirdparty
        ${YAML_CPP_LIBRARIES}
)

###########################################################################
# exe: tools + learn (ROS1-era code, opt-in via 'IKALIBR_ENABLE_TOOLS')  #
###########################################################################
if (IKALIBR_ENABLE_TOOLS)
    add_executable(
            ${PROJECT_NAME}_learn
            exe/nofree/learn.cpp
            src/nofree/logo_svg.cpp
            src/nofree/data_collect_demo.cpp
    )
    add_executable(
            ${PROJECT_NAME}_lidar_map_viewer
            exe/tool/lidar_map_viewer.cpp
    )
    add_executable(
            ${PROJECT_NAME}_data_format_transformer
            exe/tool/data_format_transformer.cpp
    )
    add_executable(
            ${PROJECT_NAME}_bag_merge
            exe/tool/bag_merge.cpp
            src/nofree/bag_merge.cpp
    )
    add_executable(
            ${PROJECT_NAME}_bag_topic_downsample
            exe/tool/bag_topic_downsample.cpp
    )
    add_executable(
            ${PROJECT_NAME}_imgs_to_bag
            exe/tool/imgs_to_bag.cpp
    )
    add_executable(
            ${PROJECT_NAME}_imu_intri_calib
            exe/tool/imu_intri_calib.cpp
            src/nofree/imu_intri_calib.cpp
    )
    add_executable(
            ${PROJECT_NAME}_raw_inertial_to_bag
            exe/tool/raw_inertial_to_bag.cpp
    )

    foreach (TOOL_TARGET
            ${PROJECT_NAME}_learn
            ${PROJECT_NAME}_lidar_map_viewer
            ${PROJECT_NAME}_data_format_transformer
            ${PROJECT_NAME}_bag_merge
            ${PROJECT_NAME}_bag_topic_downsample
            ${PROJECT_NAME}_imgs_to_bag
            ${PROJECT_NAME}_imu_intri_calib
            ${PROJECT_NAME}_raw_inertial_to_bag)
        target_include_directories(
                ${TOOL_TARGET} PUBLIC
                # include
                ${CMAKE_CURRENT_SOURCE_DIR}/include
                ${PCL_INCLUDE_DIRS}
                ${OpenCV_INCLUDE_DIRS}
        )
    endforeach ()

    target_link_libraries(
            ${PROJECT_NAME}_learn PRIVATE
            # iKalibr libraries
            ${PROJECT_NAME}_util
            # thirdparty
            ${YAML_CPP_LIBRARIES}
    )
    target_link_libraries(
            ${PROJECT_NAME}_lidar_map_viewer PRIVATE
            # thirdparty
            ${PROJECT_NAME}_util
    )
    target_link_libraries(
            ${PROJECT_NAME}_data_format_transformer PRIVATE
            # the dependent library is placed after the library that depends on it.
            ${PROJECT_NAME}_calib
            ${PROJECT_NAME}_factor
            ${PROJECT_NAME}_core
            ${PROJECT_NAME}_viewer
            ${PROJECT_NAME}_sensor
            ${PROJECT_NAME}_config
            ${PROJECT_NAME}_util
            # thirdparty
            ${YAML_CPP_LIBRARIES}
    )
    target_link_libraries(
            ${PROJECT_NAME}_bag_merge PRIVATE
            # thirdparty
            ${PROJECT_NAME}_util
            ${YAML_CPP_LIBRARIES}
    )
    target_link_libraries(
            ${PROJECT_NAME}_bag_topic_downsample PRIVATE
            # thirdparty
            ${PROJECT_NAME}_util
            ${YAML_CPP_LIBRARIES}
    )
    target_link_libraries(
            ${PROJECT_NAME}_imgs_to_bag PRIVATE
            # thirdparty
            ${PROJECT_NAME}_util
    )
    target_link_libraries(
            ${PROJECT_NAME}_imu_intri_calib PRIVATE
            # the dependent library is placed after the library that depends on it.
            ${PROJECT_NAME}_calib
            ${PROJECT_NAME}_factor
            ${PROJECT_NAME}_core
            ${PROJECT_NAME}_viewer
            ${PROJECT_NAME}_sensor
            ${PROJECT_NAME}_config
            ${PROJECT_NAME}_util
            # thirdparty
            ${YAML_CPP_LIBRARIES}
    )
    target_link_libraries(
            ${PROJECT_NAME}_raw_inertial_to_bag PRIVATE
            # thirdparty
            ${PROJECT_NAME}_util
    )
endif ()

#############
## Install ##
#############

## Mark executables for installation ('ros2 run ikalibr <exe>')
install(TARGETS
        ${PROJECT_NAME}_prog
        RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if (IKALIBR_ENABLE_TOOLS)
    install(TARGETS
            ${PROJECT_NAME}_learn
            ${PROJECT_NAME}_lidar_map_viewer
            ${PROJECT_NAME}_data_format_transformer
            ${PROJECT_NAME}_bag_merge
            ${PROJECT_NAME}_bag_topic_downsample
            ${PROJECT_NAME}_imgs_to_bag
            ${PROJECT_NAME}_imu_intri_calib
            ${PROJECT_NAME}_raw_inertial_to_bag
            RUNTIME DESTINATION lib/${PROJECT_NAME}
    )
endif ()

## Set RPATH for executables to find installed libraries ('lib' is one level up of
## 'lib/<pkg>' for the executables, and holds both the ikalibr libs and the vendored
## third-party ones)
set_target_properties(${PROJECT_NAME}_prog PROPERTIES
        INSTALL_RPATH "$ORIGIN/..")
if (IKALIBR_ENABLE_TOOLS)
    foreach (TOOL_TARGET
            ${PROJECT_NAME}_learn
            ${PROJECT_NAME}_lidar_map_viewer
            ${PROJECT_NAME}_data_format_transformer
            ${PROJECT_NAME}_bag_merge
            ${PROJECT_NAME}_bag_topic_downsample
            ${PROJECT_NAME}_imgs_to_bag
            ${PROJECT_NAME}_imu_intri_calib
            ${PROJECT_NAME}_raw_inertial_to_bag)
        set_target_properties(${TOOL_TARGET} PROPERTIES
                INSTALL_RPATH "$ORIGIN/..")
    endforeach ()
endif ()

## Mark libraries for installation
install(TARGETS
        ${PROJECT_NAME}_util
        ${PROJECT_NAME}_sensor
        ${PROJECT_NAME}_config
        ${PROJECT_NAME}_factor
        ${PROJECT_NAME}_viewer
        ${PROJECT_NAME}_core
        ${PROJECT_NAME}_calib
        ${PROJECT_NAME}_solver
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

## Mark cpp header files for installation
install(DIRECTORY include/
        DESTINATION include
        FILES_MATCHING PATTERN "*.h"
        PATTERN "*.hpp"
        PATTERN ".svn" EXCLUDE
)

## Mark other files for installation (e.g. launch and bag files, etc.)
install(DIRECTORY launch/
        DESTINATION share/${PROJECT_NAME}/launch
        FILES_MATCHING PATTERN "*.launch"
)

## Mark Python scripts for installation
install(DIRECTORY script/
        DESTINATION share/${PROJECT_NAME}/script
        FILES_MATCHING PATTERN "*.py"
        PATTERN "__pycache__" EXCLUDE
)

install(DIRECTORY model/
        DESTINATION share/${PROJECT_NAME}/model
        FILES_MATCHING PATTERN "*.obj"
)

## Install third-party libraries
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ctraj/thirdparty/tiny-viewer-install/lib/
        DESTINATION lib
        FILES_MATCHING PATTERN "*.so*"
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ctraj-install/lib/
        DESTINATION lib
        FILES_MATCHING PATTERN "*.so*"
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/veta-install/lib/
        DESTINATION lib
        FILES_MATCHING PATTERN "*.so*"
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/opengv-install/lib/
        DESTINATION lib
        FILES_MATCHING PATTERN "*.so*"
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ufomap-install/lib/
        DESTINATION lib
        FILES_MATCHING PATTERN "*.so*"
)

## Install config files
install(DIRECTORY config/
        DESTINATION share/${PROJECT_NAME}/config
        FILES_MATCHING
        PATTERN "*.yaml"
        PATTERN "*.yml"
        PATTERN "*.json"
)

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# find_package(ament_cmake_gtest REQUIRED)
# ament_add_gtest(${PROJECT_NAME}-test test/test_ikalibr.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

ament_package()
