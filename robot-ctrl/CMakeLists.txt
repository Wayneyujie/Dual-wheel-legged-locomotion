cmake_minimum_required(VERSION 3.22.0)
project(robot_ctrl)

set(CMAKE_CXX_STANDARD 17)

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PahoMqttCpp REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(CUDA REQUIRED)
# YAML依赖
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAML_CPP REQUIRED yaml-cpp)

include_directories(${CUDA_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})

file(GLOB REMOTE_FILES remote/*.cpp remote/*.cc)
add_executable(remote_node ${REMOTE_FILES})
ament_target_dependencies(remote_node
  rclcpp
  std_msgs
  nav_msgs
  sensor_msgs
  PahoMqttCpp
  rcl_interfaces
  tf2
)
target_link_libraries(remote_node
  ssl
  crypto
  boost_system
  pthread
  paho-mqtt3a
  paho-mqtt3as
  paho-mqtt3c
  paho-mqtt3cs
  paho-mqttpp3
)

file(GLOB CTRL_FILES ctrl/*.cc ctrl/*.cpp)
add_executable(ctrl_node ${CTRL_FILES})
ament_target_dependencies(ctrl_node
  rclcpp
  std_msgs
  nav_msgs
  sensor_msgs
  Eigen3
  tf2
)
target_link_libraries(ctrl_node
  ssl
  crypto
  boost_system
  pthread
  ${YAML_CPP_LIBRARIES}
)
target_include_directories(ctrl_node PRIVATE
  ${YAML_CPP_INCLUDE_DIRS}
)
file(GLOB TRON1_FILES tron1/*.cpp)
add_executable(tron1_node ${TRON1_FILES})
ament_target_dependencies(tron1_node
  rclcpp
  std_msgs
  nav_msgs
  Eigen3
  tf2
)
target_link_libraries(tron1_node
  ssl
  crypto
  boost_system
  pthread
  ${YAML_CPP_LIBRARIES}
)
target_include_directories(tron1_node PRIVATE
  ${YAML_CPP_INCLUDE_DIRS}
)


file(GLOB GIMBAL_FILES gimbal/*.cc gimbal/*.cpp gimbal/*.c)
add_executable(gimbal_node ${GIMBAL_FILES})
ament_target_dependencies(gimbal_node
  rclcpp
  std_msgs
  nav_msgs
  sensor_msgs
  Eigen3
  tf2
)
target_link_libraries(gimbal_node
  ssl
  crypto
  boost_system
  pthread
  ${YAML_CPP_LIBRARIES}
)
target_include_directories(gimbal_node PRIVATE
  ${YAML_CPP_INCLUDE_DIRS}
)

file(GLOB JOY_FILES joy/*.cc joy/*.cpp)
add_executable(joy_node ${JOY_FILES})
ament_target_dependencies(joy_node
  rclcpp
  std_msgs
  sensor_msgs
)
target_link_libraries(joy_node
  ssl
  crypto
  boost_system
  pthread
  ${YAML_CPP_LIBRARIES}
)
target_include_directories(joy_node PRIVATE
  ${YAML_CPP_INCLUDE_DIRS}
)

# 安装Python脚本
install(PROGRAMS
  script/body.py
  script/tron1.py
  script/nek.py
  script/audio_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

# 安装可执行文件
install(TARGETS
  joy_node
  gimbal_node
  tron1_node
  ctrl_node
  remote_node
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
