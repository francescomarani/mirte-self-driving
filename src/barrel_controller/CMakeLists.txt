cmake_minimum_required(VERSION 3.8)
project(barrel_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vision_msgs REQUIRED)

add_library(avoidance STATIC src/avoidance.cpp)
target_include_directories(avoidance PUBLIC include)

add_executable(barrel_controller_node src/barrel_controller_node.cpp)
target_link_libraries(barrel_controller_node avoidance)
ament_target_dependencies(barrel_controller_node
  geometry_msgs rclcpp tf2_geometry_msgs tf2_ros vision_msgs)

install(TARGETS barrel_controller_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_avoidance test/test_avoidance.cpp)
  target_link_libraries(test_avoidance avoidance)
endif()

ament_package()
