# SPDX-FileCopyrightText: NVIDIA CORPORATION & AFFILIATES
# Copyright (c) 2022-2024 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22.1)
project(robot_sensors LANGUAGES C CXX)

# 设置 CMake 策略
cmake_policy(SET CMP0144 NEW)  # 使用大写 PACKAGENAME_ROOT 变量
# cmake_policy(SET CMP0146 NEW)  # 注释掉这行，允许使用FindCUDA

# 添加FindCUDA.cmake的路径
list(APPEND CMAKE_MODULE_PATH "/usr/share/cmake-4.1/Modules")

execute_process(COMMAND uname -m COMMAND tr -d '\n' OUTPUT_VARIABLE ARCHITECTURE)
message(STATUS "Architecture: ${ARCHITECTURE}")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  if(${ARCHITECTURE} STREQUAL "aarch64")
    add_compile_options(-Wall -Wextra -Wpedantic -DROS_ARCH_AARCH64)
  elseif(${ARCHITECTURE} STREQUAL "x86_64")
    add_compile_options(-Wall -Wextra -Wpedantic -DROS_ARCH_X86_64)
  endif()
endif()

# ROS2 依赖
find_package(ament_cmake_auto REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(image_transport REQUIRED)
find_package(image_transport_plugins REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
pkg_check_modules(SERIAL REQUIRED libserial)

# YAML依赖
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAML_CPP REQUIRED yaml-cpp)

# Eigen依赖
find_package(Eigen3 REQUIRED)

# 使用旧的CUDA查找方式，兼容OpenCV 4.10.0
find_package(CUDA REQUIRED)

# 启用 CUDA
enable_language("CUDA")

# Jetson 多媒体 API
set(JETSON_MULTI_MEDIA_API_DIR /usr/src/jetson_multimedia_api)
set(JETSON_MULTI_MEDIA_API_CLASS_DIR ${JETSON_MULTI_MEDIA_API_DIR}/samples/common/classes)
set(JETSON_MULTI_MEDIA_API_INCLUDE_DIR ${JETSON_MULTI_MEDIA_API_DIR}/include/)
set(TEGRA_ARMABI /usr/lib/aarch64-linux-gnu/)

# Jetson 多媒体 API 源文件
list(APPEND NVJPEG_SRC
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvBuffer.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvElement.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvElementProfiler.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvJpegDecoder.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvJpegEncoder.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvLogging.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvUtils.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvV4l2Element.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvV4l2ElementPlane.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvVideoDecoder.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvVideoEncoder.cpp
  ${JETSON_MULTI_MEDIA_API_CLASS_DIR}/NvBufSurface.cpp
)

# 添加调试信息来检查 cv_bridge 的包含路径
message(STATUS "cv_bridge include dirs: ${cv_bridge_INCLUDE_DIRS}")

include_directories(
  ${rclcpp_INCLUDE_DIRS}
  ${rcl_interfaces_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${cv_bridge_INCLUDE_DIRS}
  /opt/ros/humble/include/cv_bridge
  ${message_filters_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
  ${JETSON_MULTI_MEDIA_API_INCLUDE_DIR}
  ${JETSON_MULTI_MEDIA_API_DIR}/include/libjpeg-8b
  ${CUDA_INCLUDE_DIRS}
  ${SERIAL_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

link_directories(
  ${PCL_LIBRARY_DIRS}
  ${rclcpp_LIBRARY_DIRS}
  ${rcl_interfaces_LIBRARY_DIRS}
  ${sensor_msgs_LIBRARY_DIRS}
  /opt/ros/humble/lib
  ${message_filters_LIBRARY_DIRS}
  ${pcl_conversions_LIBRARY_DIRS}
  ${tf2_LIBRARY_DIRS}
  ${tf2_ros_LIBRARY_DIRS}
  /usr/lib/aarch64-linux-gnu/tegra
  /usr/local/cuda/targets/aarch64-linux/lib)

aux_source_directory(./cam DIR_SRCS)

# add_executable(${PROJECT_NAME}_node ${DIR_SRCS} ${NVJPEG_SRC} src/stereo.cu)
add_executable(${PROJECT_NAME}_node ${DIR_SRCS} ${NVJPEG_SRC})

target_link_libraries(${PROJECT_NAME}_node
  ${rclcpp_LIBRARIES}
  ${rcl_interfaces_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${pcl_conversions_LIBRARIES}
  ${message_filters_LIBRARIES}
  cv_bridge
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
  ${image_transport_LIBRARIES}
  ${image_transport_plugins_LIBRARIES}
  ${SERIAL_LIBRARIES}
  ${tf2_LIBRARIES}
  ${tf2_ros_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
  nvvpi
  nvv4l2
  EGL
  GLESv2
  X11
  pthread
  nvbufsurface
  nvbufsurftransform
  nvjpeg
  nvosd
  drm
  v4l2
  cudart
  cuda
  vulkan
  jetson-utils
)

set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME ${PROJECT_NAME})

aux_source_directory(./imu DIR_IMU_SRCS)
add_executable(imu_node ${DIR_IMU_SRCS})
target_link_libraries(imu_node
  ${rclcpp_LIBRARIES}
  ${rcl_interfaces_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${SERIAL_LIBRARIES}
)
# 安装目标
install(TARGETS ${PROJECT_NAME}_node imu_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装参数文件
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME})

# 安装launch文件
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
