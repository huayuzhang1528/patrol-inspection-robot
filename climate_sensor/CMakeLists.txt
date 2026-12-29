cmake_minimum_required(VERSION 3.16)
project(climate_sensor C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wshadow)

set(dependencies diagnostic_msgs nav_msgs patrol_interfaces rclcpp)
find_package(ament_cmake REQUIRED)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

# The same files run on the STM32, see firmware/Makefile.
add_library(firmware_core STATIC
  firmware/core/clock_sync.c firmware/core/ntp.c firmware/core/sensor_packet.c)
target_include_directories(firmware_core PUBLIC firmware/core)

add_library(climate_nodes STATIC
  src/climate_receiver.cpp src/simulated_board.cpp src/udp_socket.cpp)
target_include_directories(climate_nodes PUBLIC include)
target_link_libraries(climate_nodes PUBLIC firmware_core)
ament_target_dependencies(climate_nodes PUBLIC ${dependencies})

foreach(node climate_receiver simulated_board)
  add_executable(${node} src/${node}_main.cpp)
  target_link_libraries(${node} climate_nodes)
endforeach()
install(TARGETS climate_receiver simulated_board DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  add_executable(test_core test/test_core.c)
  target_link_libraries(test_core firmware_core m)
  ament_add_test(test_core GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND $<TARGET_FILE:test_core>)
  ament_add_ros_isolated_gtest(test_nodes test/test_nodes.cpp TIMEOUT 60)
  target_link_libraries(test_nodes climate_nodes)
endif()

ament_package()
