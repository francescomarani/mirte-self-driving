cmake_minimum_required(VERSION 3.8)
project(pcl_obstacle_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree segmentation)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

add_library(obstacle_extraction STATIC src/obstacle_extraction.cpp)
target_include_directories(obstacle_extraction PUBLIC include)
target_include_directories(obstacle_extraction SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(obstacle_extraction ${PCL_LIBRARIES})

add_executable(obstacle_detector_node src/obstacle_detector_node.cpp)
target_link_libraries(obstacle_detector_node obstacle_extraction)
ament_target_dependencies(obstacle_detector_node
  pcl_conversions rclcpp sensor_msgs vision_msgs)

install(TARGETS obstacle_detector_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_obstacle_extraction test/test_obstacle_extraction.cpp)
  target_link_libraries(test_obstacle_extraction obstacle_extraction)
endif()

ament_package()
