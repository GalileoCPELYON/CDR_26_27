cmake_minimum_required(VERSION 3.22)
project(galileo_sim_motors LANGUAGES C CXX)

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

# The motor board's own sources, compiled here exactly as for the host tests:
# lib/core, the codec of the CAN catalogue and robot_params.h generated from
# their single sources, and the simulated MKS and MPU6050 of host/model.
set(MOTORS_FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../firmware/motors_g473"
  CACHE PATH "the motors_g473 firmware project")
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
include("${MOTORS_FIRMWARE_DIR}/cmake/motors_core.cmake")

# The board in Gazebo, a system found through GZ_SIM_SYSTEM_PLUGIN_PATH,
# which the environment hook sets.
add_library(galileo_motor_board_system SHARED src/motor_board.cpp ${FIRMWARE_COMMON_DATAGRAM})
target_include_directories(galileo_motor_board_system PRIVATE ${FIRMWARE_COMMON_HOST_INCLUDE})
target_link_libraries(galileo_motor_board_system
  board_model
  gz-msgs::gz-msgs
  gz-plugin::register
  gz-sim::gz-sim
  gz-transport::gz-transport
)
target_compile_options(galileo_motor_board_system PRIVATE -Wall -Wextra -Wpedantic -Werror)
install(TARGETS galileo_motor_board_system LIBRARY DESTINATION lib)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
