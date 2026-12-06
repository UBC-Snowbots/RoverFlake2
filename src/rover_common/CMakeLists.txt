cmake_minimum_required(VERSION 3.8)
project(rover_common)

find_package(ament_cmake REQUIRED)
find_package(rover_arm_common REQUIRED)
find_package(sensor_msgs REQUIRED)

install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(rover_arm_common sensor_msgs)

ament_package()
