cmake_minimum_required(VERSION 3.16)
project(lidar_elevation LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
add_executable(lidar_elevation_node src/node.cpp)
target_include_directories(lidar_elevation_node PRIVATE include)
ament_target_dependencies(lidar_elevation_node rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs tf2 tf2_ros)
target_compile_options(lidar_elevation_node PRIVATE -Wall -Wextra)
install(TARGETS lidar_elevation_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME stereo_odometry_dual_output
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/dual_output_smoke.py
            $<TARGET_FILE:lidar_elevation_node>)
  set_tests_properties(stereo_odometry_dual_output PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=86;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
    TIMEOUT 30)
  add_test(NAME stereo_odometry_compact_fdm
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/dual_output_smoke.py
            $<TARGET_FILE:lidar_elevation_node> --compact)
  set_tests_properties(stereo_odometry_compact_fdm PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=87;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
    TIMEOUT 30)
  add_test(NAME stereo_lidar_supplement
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/lidar_supplement_smoke.py
            $<TARGET_FILE:lidar_elevation_node>)
  set_tests_properties(stereo_lidar_supplement PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=88;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
    TIMEOUT 30)
  add_test(NAME stereo_lidar_projected
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/lidar_supplement_smoke.py
            $<TARGET_FILE:lidar_elevation_node> --project)
  set_tests_properties(stereo_lidar_projected PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=89;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
    TIMEOUT 30)
  add_executable(grid_test test/grid_test.cpp)
  target_include_directories(grid_test PRIVATE include)
  target_compile_options(grid_test PRIVATE -UNDEBUG)
  add_test(NAME grid_test COMMAND grid_test)
  add_executable(spatial_history_test test/spatial_history_test.cpp)
  target_include_directories(spatial_history_test PRIVATE include)
  target_compile_options(spatial_history_test PRIVATE -UNDEBUG)
  add_test(NAME spatial_history_test COMMAND spatial_history_test)
  add_executable(mean_fill_test test/mean_fill_test.cpp)
  target_include_directories(mean_fill_test PRIVATE include)
  target_compile_options(mean_fill_test PRIVATE -UNDEBUG)
  add_test(NAME mean_fill_test COMMAND mean_fill_test)
  add_executable(outlier_filter_test test/outlier_filter_test.cpp)
  target_include_directories(outlier_filter_test PRIVATE include)
  target_compile_options(outlier_filter_test PRIVATE -UNDEBUG)
  add_test(NAME outlier_filter_test COMMAND outlier_filter_test)
  add_executable(base_yaw_grid_test test/base_yaw_grid_test.cpp)
  target_include_directories(base_yaw_grid_test PRIVATE include)
  target_compile_options(base_yaw_grid_test PRIVATE -UNDEBUG)
  add_test(NAME base_yaw_grid_test COMMAND base_yaw_grid_test)
endif()
ament_package()
