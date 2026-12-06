cmake_minimum_required(VERSION 3.8)
project(rover_common)

find_package(ament_cmake REQUIRED)
find_package(rover_moteus_common REQUIRED)
find_package(rover_utils REQUIRED)
find_package(sensor_msgs REQUIRED)

# Header-only package: nothing to compile, just export the include directory.
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(rover_moteus_common rover_utils sensor_msgs)

ament_package()
