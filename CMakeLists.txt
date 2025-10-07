cmake_minimum_required(VERSION 3.8)
project(sumo_its_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# There is a workaround to find the GeographicLib that needs to be exported to all downstream packages
# Workaround to find GeographicLib according to https://bugs.launchpad.net/ubuntu/+source/geographiclib/+bug/1805173
set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH};/usr/share/cmake/geographiclib")

find_package(ament_cmake REQUIRED)
find_package(GeographicLib REQUIRED)
find_package(perception_msgs REQUIRED)
find_package(perception_msgs_utils REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

set(TARGET_NAME sumo_its_interface)

add_executable(${TARGET_NAME}
  src/sumo_its_interface.cpp
  src/utils.cpp
)

target_include_directories(${TARGET_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${TARGET_NAME} PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(${TARGET_NAME}
  ackermann_msgs
  geometry_msgs
  nav_msgs
  rclcpp
  perception_msgs
  perception_msgs_utils
)

find_library(SUMOCPP_LIB sumocpp)
target_link_libraries(${TARGET_NAME}
  ${SUMOCPP_LIB}
  ${GeographicLib_LIBRARIES}
)

install(TARGETS ${TARGET_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(constant_teleop src/constant_teleop.cpp)
ament_target_dependencies(constant_teleop rclcpp ackermann_msgs)
install(TARGETS constant_teleop DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
