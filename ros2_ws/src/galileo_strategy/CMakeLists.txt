cmake_minimum_required(VERSION 3.20)
project(galileo_strategy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(galileo_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tinyxml2 REQUIRED)

# Leaves, point table and playbook: no ROS, so the tests drive them with a
# fake robot.
add_library(${PROJECT_NAME}_leaves STATIC
  src/actuators.cpp src/failures.cpp src/leaves.cpp src/operations.cpp src/playbook.cpp src/points.cpp)
target_compile_features(${PROJECT_NAME}_leaves PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_leaves PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(${PROJECT_NAME}_leaves
  PUBLIC behaviortree_cpp::behaviortree_cpp
  PRIVATE ${galileo_interfaces_TARGETS} tinyxml2::tinyxml2)

add_executable(strategy src/strategy_node.cpp)
target_link_libraries(strategy
  ${PROJECT_NAME}_leaves
  ${galileo_interfaces_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action)

install(TARGETS strategy DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config themes DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_gtest(test_operations test/test_operations.cpp)
  target_link_libraries(test_operations ${PROJECT_NAME}_leaves)
  ament_add_gtest(test_leaves test/test_leaves.cpp)
  target_link_libraries(test_leaves ${PROJECT_NAME}_leaves ${galileo_interfaces_TARGETS})
  target_compile_definitions(test_leaves PRIVATE
    GALILEO_STRATEGY_THEMES="${CMAKE_CURRENT_SOURCE_DIR}/themes")
  ament_add_pytest_test(test_action_transport test/test_action_transport.py TIMEOUT 60)
  ament_add_pytest_test(test_themes test/test_themes.py TIMEOUT 30)
endif()

ament_package()
