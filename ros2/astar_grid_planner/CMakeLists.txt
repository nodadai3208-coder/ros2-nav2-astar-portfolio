cmake_minimum_required(VERSION 3.16)
project(astar_grid_planner LANGUAGES CXX)

option(ASTAR_CORE_ONLY "Build and test the search algorithm without ROS 2" OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(astar_core STATIC src/grid.cpp)
target_include_directories(astar_core PUBLIC include)
target_compile_features(astar_core PUBLIC cxx_std_17)

include(CTest)
if(BUILD_TESTING)
  add_executable(astar_core_test test/test_grid.cpp)
  target_link_libraries(astar_core_test PRIVATE astar_core)
  add_test(NAME astar_core_test COMMAND astar_core_test)
endif()

if(NOT ASTAR_CORE_ONLY)
  find_package(ament_cmake REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_ros REQUIRED)

  add_executable(astar_node src/astar_node.cpp)
  ament_target_dependencies(astar_node geometry_msgs nav_msgs rclcpp tf2 tf2_ros)
  target_link_libraries(astar_node astar_core)
  install(TARGETS astar_node DESTINATION lib/${PROJECT_NAME})
  ament_package()
endif()
