cmake_minimum_required(VERSION 3.8)
project(rover_odom)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(diagnostic_updater REQUIRED)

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
  ament_add_gtest(test_odom_filter
    test/test_odom_filter.cpp
  )
  target_link_libraries(test_odom_filter odom_lib)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(odom_node src/main.cpp)
target_link_libraries(odom_node odom_lib)

add_library(odom_lib STATIC
  src/odom_node.cpp
  src/odom_filter.cpp
)

ament_target_dependencies(odom_lib
  rclcpp
  nav_msgs
  geometry_msgs
  tf2_ros
  diagnostic_updater
)

target_compile_features(odom_lib PUBLIC cxx_std_20)

target_include_directories(odom_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(TARGETS odom_node DESTINATION lib/${PROJECT_NAME})
ament_package()
