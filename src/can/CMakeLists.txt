cmake_minimum_required(VERSION 3.8)
project(can)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Where comms.h / device_ids.h live (FirmFlake submodule). comms.c is compiled
# into each executable that needs it.
# Override with: colcon build --cmake-args -DCOMMS_DIR=/path/to/comms
set(COMMS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../FirmFlake/common_libraries/comms"
  CACHE PATH "Directory containing comms.h and device_ids.h")

if(NOT EXISTS "${COMMS_DIR}/comms.h")
  message(FATAL_ERROR
    "comms.h not found in ${COMMS_DIR}. "
    "Run `git submodule update --init FirmFlake`, or set -DCOMMS_DIR=<dir containing comms.h>.")
endif()

include_directories(include ${COMMS_DIR})

# SocketCAN <-> ROS 2 bridge, one node per CAN loop
add_executable(generic_can_hardware_interface
  src/generic_can_hardware_interface.cpp
  src/socket_can.cpp
  ${COMMS_DIR}/comms.c)
ament_target_dependencies(generic_can_hardware_interface rclcpp rover_msgs)

# Translators: ROS topics <-> comms frames on /can/<loop_name>/...
add_executable(ptz_translator src/ptz_translator.cpp ${COMMS_DIR}/comms.c)
ament_target_dependencies(ptz_translator rclcpp rover_msgs geometry_msgs)

add_executable(mini_rover_translator src/mini_rover_translator.cpp ${COMMS_DIR}/comms.c)
ament_target_dependencies(mini_rover_translator rclcpp rover_msgs geometry_msgs)

add_executable(lighting_translator src/lighting_translator.cpp ${COMMS_DIR}/comms.c)
ament_target_dependencies(lighting_translator rclcpp rover_msgs std_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS launch/can_bringup.sh DESTINATION share/${PROJECT_NAME}/launch)

install(TARGETS
    generic_can_hardware_interface
    ptz_translator
    mini_rover_translator
    lighting_translator
    DESTINATION lib/${PROJECT_NAME})

ament_package()
