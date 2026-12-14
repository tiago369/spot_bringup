cmake_minimum_required(VERSION 3.8)
project(spot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(spot_driver REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(point_cloud_transport REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

add_executable(pointcloud_merger_node src/pointcloud_merger_node.cpp)

target_include_directories(pointcloud_merger_node PUBLIC
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(pointcloud_merger_node
  rclcpp
  sensor_msgs
  tf2_ros
  tf2_sensor_msgs
  pcl_conversions
)

target_link_libraries(pointcloud_merger_node
  ${PCL_LIBRARIES}
)

install(TARGETS pointcloud_merger_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/cmd_vel_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
