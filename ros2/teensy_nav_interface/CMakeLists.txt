cmake_minimum_required(VERSION 3.14)
project(teensy_nav_interface)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Build the same USB implementation used by navigator_cpp directly so this
# package can be built from the checkout without a system-wide installation.
get_filename_component(NAVIGATOR_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
add_executable(teensy_nav_node src/teensy_nav_node.cpp
  "${NAVIGATOR_ROOT}/src/00_lib_nav/teensy_board.cpp")
target_compile_features(teensy_nav_node PRIVATE cxx_std_17)
target_include_directories(teensy_nav_node PRIVATE "${NAVIGATOR_ROOT}/include")
ament_target_dependencies(teensy_nav_node rclcpp sensor_msgs std_msgs)
install(TARGETS teensy_nav_node DESTINATION lib/${PROJECT_NAME})
ament_package()
