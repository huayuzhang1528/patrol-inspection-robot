cmake_minimum_required(VERSION 3.16)
project(patrol_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/run_scenario.py DESTINATION lib/${PROJECT_NAME})

ament_package()
