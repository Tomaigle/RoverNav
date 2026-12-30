cmake_minimum_required(VERSION 3.8)
project(rover_vehicle)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)

find_package(rover_interfaces REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ackermann_clamp test/test_ackermann_clamp.cpp)
  target_link_libraries(test_ackermann_clamp vehicle_lib)
  ament_lint_auto_find_test_dependencies()
endif()

add_library(vehicle_lib STATIC
  src/vehicle_node.cpp
  src/mavros_backend.cpp
  src/ackermann_model.cpp
  src/command_manager.cpp
  src/vehicle_state.cpp
)

target_compile_features(vehicle_lib PUBLIC cxx_std_20)

target_include_directories(vehicle_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(
  vehicle_lib
  rclcpp
  sensor_msgs
  nav_msgs
  mavros_msgs
  rover_interfaces
  geometry_msgs
)

add_executable(vehicle_node src/main.cpp)
target_link_libraries(vehicle_node vehicle_lib)

install(TARGETS vehicle_node DESTINATION lib/${PROJECT_NAME})
ament_package()
