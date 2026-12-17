cmake_minimum_required(VERSION 3.8)
project(lidar_filter_node)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)

# ROS-independent filtering pipeline (unit-tested without a running ROS graph)
add_library(filter_pipeline STATIC src/filter_pipeline.cpp)
set_target_properties(filter_pipeline PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(filter_pipeline PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS})
target_compile_definitions(filter_pipeline PUBLIC ${PCL_DEFINITIONS})
target_link_libraries(filter_pipeline PUBLIC ${PCL_LIBRARIES})

add_executable(lidar_filter_node src/lidar_filter_node.cpp)
target_link_libraries(lidar_filter_node filter_pipeline)
ament_target_dependencies(lidar_filter_node rclcpp sensor_msgs pcl_conversions)

install(TARGETS lidar_filter_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_filter_pipeline test/test_filter_pipeline.cpp)
  target_link_libraries(test_filter_pipeline filter_pipeline)
endif()

ament_package()
