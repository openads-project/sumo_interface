cmake_minimum_required(VERSION 3.8)
project(sumo_its_interface)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(perception_msgs REQUIRED)
find_package(perception_msgs_utils REQUIRED)

add_executable(interface_node src/interface_node.cpp)
ament_target_dependencies(interface_node rclcpp ament_index_cpp perception_msgs perception_msgs_utils)

find_library(SUMOCPP_LIB sumocpp)
target_link_libraries(interface_node ${SUMOCPP_LIB})

install(TARGETS interface_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY example
  DESTINATION share/${PROJECT_NAME})

ament_package()
