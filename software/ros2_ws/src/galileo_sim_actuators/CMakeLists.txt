cmake_minimum_required(VERSION 3.22)
project(galileo_sim_actuators LANGUAGES C CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)

# The actuator board's own sources, compiled here exactly as for the host
# tests (ADR-070): lib/core, the codec of the CAN catalogue and robot_params.h
# generated from their single sources, and the simulated TMC2209 and AX-12A
# of host/model. A project of its own: the motor board's defines the same
# targets (core, board_model, robot_params_if).
set(ACTUATORS_FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../firmware/actuators_g0b1"
  CACHE PATH "the actuators_g0b1 firmware project")
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
include("${ACTUATORS_FIRMWARE_DIR}/cmake/actuators_core.cmake")

# The board in Gazebo, a system found through GZ_SIM_SYSTEM_PLUGIN_PATH,
# which the environment hook sets.
add_library(galileo_actuator_board_system SHARED
  src/actuator_board.cpp ${FIRMWARE_COMMON_DATAGRAM})
target_include_directories(galileo_actuator_board_system PRIVATE ${FIRMWARE_COMMON_HOST_INCLUDE})
target_link_libraries(galileo_actuator_board_system
  board_model
  gz-msgs::gz-msgs
  gz-plugin::register
  gz-sim::gz-sim
  gz-transport::gz-transport
)
target_compile_options(galileo_actuator_board_system PRIVATE -Wall -Wextra -Wpedantic -Werror)
install(TARGETS galileo_actuator_board_system LIBRARY DESTINATION lib)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
