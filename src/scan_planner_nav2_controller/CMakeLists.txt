cmake_minimum_required(VERSION 3.8)
project(scan_planner_nav2_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(frontier_exploration_ros2 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(go2_nav2_recovery REQUIRED)
find_package(go2_surface_3d_planner REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/scan_planner_controller.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}
  frontier_exploration_ros2
  go2_surface_3d_planner octomap_msgs go2_nav2_recovery geometry_msgs std_msgs nav2_core nav2_costmap_2d nav_msgs pluginlib rclcpp
  rclcpp_lifecycle tf2 tf2_geometry_msgs tf2_ros)

pluginlib_export_plugin_description_file(nav2_core scan_planner_controller.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pose_path_tracker test/test_pose_path_tracker.cpp)
  target_include_directories(test_pose_path_tracker PRIVATE include)
endif()

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES scan_planner_controller.xml DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  frontier_exploration_ros2
  geometry_msgs std_msgs nav2_core nav2_costmap_2d nav_msgs pluginlib rclcpp
  rclcpp_lifecycle tf2 tf2_geometry_msgs tf2_ros)
ament_package()
