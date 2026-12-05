cmake_minimum_required(VERSION 3.16)
project(station_tracker)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)

add_library(station_tracker_core src/tracker.cpp src/measurement_queue.cpp)
target_compile_features(station_tracker_core PUBLIC cxx_std_17)
target_include_directories(station_tracker_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(station_tracker_core builtin_interfaces geometry_msgs interfaces)

add_executable(station_tracker src/station_tracker_node.cpp)
target_link_libraries(station_tracker station_tracker_core)
ament_target_dependencies(station_tracker rclcpp std_srvs)

install(TARGETS station_tracker_core EXPORT tracker_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(TARGETS station_tracker DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(tracker_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(builtin_interfaces geometry_msgs interfaces)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(tracker_test test/tracker_test.cpp)
  target_link_libraries(tracker_test station_tracker_core)
endif()

ament_package()
