cmake_minimum_required(VERSION 3.20)
project(galileo_robot_bringup)

find_package(ament_cmake REQUIRED)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(
    unavailable_backend
    test/test_unavailable_backend.py
    TIMEOUT 10
  )
endif()

ament_package()
