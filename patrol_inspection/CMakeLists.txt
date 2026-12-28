cmake_minimum_required(VERSION 3.16)
project(patrol_inspection)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wshadow)

set(dependencies geometry_msgs nav2_msgs nav_msgs patrol_interfaces rclcpp rclcpp_action
  ros_gz_interfaces sensor_msgs std_srvs tf2 tf2_geometry_msgs tf2_ros)
find_package(ament_cmake REQUIRED)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

# The nodes are a library so that the tests can run them in their own process.
add_library(patrol_nodes STATIC src/controller_node.cpp src/mission_node.cpp)
target_include_directories(patrol_nodes PUBLIC include)
ament_target_dependencies(patrol_nodes PUBLIC ${dependencies})

foreach(node controller mission)
  add_executable(${node}_node src/${node}_main.cpp)
  target_link_libraries(${node}_node patrol_nodes)
endforeach()
install(TARGETS controller_node mission_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_gtest(test_logic test/test_logic.cpp)
  target_link_libraries(test_logic patrol_nodes)
  # Isolated: each runs in a ROS domain of its own.
  foreach(name test_controller_node test_mission_node)
    ament_add_ros_isolated_gtest(${name} test/${name}.cpp TIMEOUT 120)
    target_link_libraries(${name} patrol_nodes)
  endforeach()
endif()

ament_package()
