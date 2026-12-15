cmake_minimum_required(VERSION 3.8)
project(castor_supervisor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(yasmin REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(castor_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(supervisor src/supervisor_node.cpp)
target_include_directories(supervisor PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(supervisor rclcpp yasmin behaviortree_cpp castor_interfaces)

# Temporary mission state machine: take-off, MARL to a goal, hold, land.
add_executable(mission src/mission_node.cpp)
target_include_directories(mission PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(mission rclcpp castor_interfaces geometry_msgs nav_msgs)

# The app's RAPTOR switch: fly a figure 8 in RAPTOR while it is on.
add_executable(raptor8 src/raptor8_node.cpp)
target_include_directories(raptor8 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(raptor8 rclcpp castor_interfaces nav_msgs)

# TEMPORARY (feat/flight-tests): the app's team flight tests.
add_executable(flight_test src/flight_test_node.cpp)
target_include_directories(flight_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(flight_test rclcpp castor_interfaces geometry_msgs nav_msgs sensor_msgs)

install(TARGETS supervisor mission raptor8 flight_test DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rules test/test_rules.cpp)
  target_include_directories(test_rules PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_mission test/test_mission.cpp)
  target_include_directories(test_mission PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_raptor8 test/test_raptor8.cpp)
  target_include_directories(test_raptor8 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_flight_test test/test_flight_test.cpp)
  target_include_directories(test_flight_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

ament_package()
