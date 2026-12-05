cmake_minimum_required(VERSION 3.8)
project(object_detection_demo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/replay DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch viewer DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(replay_checks test/test_report.py)
  ament_add_pytest_test(native_replay test/test_replay.py TIMEOUT 120)
endif()

ament_package()
