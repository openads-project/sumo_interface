cmake_minimum_required(VERSION 3.8)
project(sumo_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# There is a workaround to find the GeographicLib that needs to be exported to all downstream packages
# Workaround to find GeographicLib according to https://bugs.launchpad.net/ubuntu/+source/geographiclib/+bug/1805173
set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH};/usr/share/cmake/geographiclib")

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(GeographicLib REQUIRED)
find_package(perception_msgs REQUIRED)
find_package(perception_msgs_utils REQUIRED)
find_package(rclcpp REQUIRED)
find_package(route_planning_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(etsi_its_cam_msgs REQUIRED)
find_package(etsi_its_cpm_ts_msgs REQUIRED)
find_package(etsi_its_msgs_utils REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(openads_etsi_its_conversion REQUIRED)
find_package(plan_route_action_client REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(SDL2 REQUIRED)
find_package(SDL2_ttf REQUIRED)

set(TARGET_NAME sumo_interface)

add_executable(${TARGET_NAME}
  src/connected_vehicle_route.cpp
  src/connected_vehicle_route_request.cpp
  src/object_list_source.cpp
  src/sumo_interface.cpp
  src/utils.cpp
)

add_executable(sumo_manual_control
  src/sumo_manual_control.cpp
)

target_include_directories(${TARGET_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${TARGET_NAME} PUBLIC c_std_99 cxx_std_17)
target_compile_features(sumo_manual_control PUBLIC c_std_99 cxx_std_17)

target_include_directories(sumo_manual_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${TARGET_NAME}
  ackermann_msgs
  ament_index_cpp
  etsi_its_cam_msgs
  etsi_its_cpm_ts_msgs
  etsi_its_msgs_utils
  geometry_msgs
  nav_msgs
  rclcpp
  perception_msgs
  perception_msgs_utils
  plan_route_action_client
  route_planning_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
)

ament_target_dependencies(sumo_manual_control
  ackermann_msgs
  rclcpp
  std_msgs
)

find_library(SUMOCPP_LIB sumocpp)
target_link_libraries(${TARGET_NAME}
  ${SUMOCPP_LIB}
  ${GeographicLib_LIBRARIES}
  openads_etsi_its_conversion::openads_etsi_its_conversion
  tinyxml2::tinyxml2
)

target_link_libraries(sumo_manual_control
  SDL2::SDL2
  SDL2_ttf::SDL2_ttf
)

install(TARGETS sumo_manual_control
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${TARGET_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY maps
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  cmake_host_system_information(RESULT ament_cmake_clang_tidy_JOBS QUERY NUMBER_OF_LOGICAL_CORES)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_clang_format_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/format/.clang-format)
  set(ament_cmake_clang_tidy_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/.clang-tidy)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/ament_flake8.ini)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(${TARGET_NAME}_test
    test/test_connected_vehicle_route.cpp
    test/test_connected_vehicle_route_request.cpp
    test/test_object_list_source.cpp
    src/connected_vehicle_route.cpp
    src/connected_vehicle_route_request.cpp
    src/object_list_source.cpp
    src/utils.cpp
  )
  target_include_directories(${TARGET_NAME}_test PUBLIC include)
  target_compile_features(${TARGET_NAME}_test PUBLIC cxx_std_17)
  ament_target_dependencies(${TARGET_NAME}_test
    etsi_its_cam_msgs
    etsi_its_cpm_ts_msgs
    geometry_msgs
    perception_msgs
    plan_route_action_client
    rclcpp
    route_planning_msgs
    tf2
  )
  target_link_libraries(${TARGET_NAME}_test
    ${SUMOCPP_LIB}
    ${GeographicLib_LIBRARIES}
    tinyxml2::tinyxml2
  )
endif()

ament_package()
