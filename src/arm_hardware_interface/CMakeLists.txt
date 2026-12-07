cmake_minimum_required(VERSION 3.8)
project(arm_hardware_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rover_common REQUIRED)
find_package(rover_moteus_common REQUIRED)
find_package(serial REQUIRED)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../external_pkgs/moteus moteus_build)

include_directories(include stepper_arm)

# CAN-FD driver for arm
add_executable(moteus_driver src/arm_driver_node.cpp)
ament_target_dependencies(moteus_driver rclcpp rover_msgs std_msgs sensor_msgs rover_common rover_moteus_common)

# Legacy Stepper Arm
add_executable(stepper_arm_driver stepper_arm/ArmSerialInterface.cpp)
ament_target_dependencies(stepper_arm_driver rclcpp rover_msgs sensor_msgs rover_common serial)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/)
install(DIRECTORY stepper_arm/ DESTINATION stepper_arm/)

install(TARGETS 
    moteus_driver
    stepper_arm_driver
    DESTINATION lib/${PROJECT_NAME})

ament_export_include_directories(include stepper_arm)

ament_package()