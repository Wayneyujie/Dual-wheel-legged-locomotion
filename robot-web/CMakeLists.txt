cmake_minimum_required(VERSION 3.22.0)
project(robot_web)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Protobuf REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(
  src
  ${rclcpp_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

aux_source_directory(./src DIR_SRCS)

add_executable(${PROJECT_NAME}_node ${DIR_SRCS})

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  sensor_msgs
  std_msgs
  OpenCV
  Protobuf
)

install(TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/inference.py
  scripts/inference_v1.py
  scripts/web_ctrl.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/index.html
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES 
  web.html
  scripts/mapx.npy
  scripts/mapy.npy
  DESTINATION share/${PROJECT_NAME}
)

ament_package()