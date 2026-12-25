cmake_minimum_required(VERSION 3.8)
project(barrel_track_simulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/person_detector.py DESTINATION lib/${PROJECT_NAME})

ament_package()
