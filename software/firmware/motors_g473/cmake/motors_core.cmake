# The board's logic, for whichever build includes this file: the firmware
# project itself (cross or host), and on the PC the Gazebo system of
# galileo_sim_motors, which runs the same lib/core in the simulation (ADR-054).
#
# Defines robot_params_if (robot_params.h from robot.yaml) and core, over
# can_catalog and firmware_common (common/cmake/firmware_common.cmake); when
# not cross-compiling, also board_model (host/model: the board without its
# robot). Generated files go to ${CMAKE_CURRENT_BINARY_DIR}/generated.

set(MOTORS_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
cmake_path(NORMAL_PATH MOTORS_ROOT)

# The C standard, the CAN catalogue codec and the modules every board shares
# (software/firmware/common).
include("${MOTORS_ROOT}/../common/cmake/firmware_common.cmake")
set(MOTORS_WARNINGS ${FIRMWARE_WARNINGS})

# robot.yaml stays the single source of truth for the geometry.
set(ROBOT_YAML "${MOTORS_ROOT}/../../ros2_ws/src/galileo_config/config/robot.yaml"
    CACHE FILEPATH "robot.yaml providing the odometry geometry")
add_custom_command(
    OUTPUT "${GENERATED_DIR}/robot_params.h"
    COMMAND Python3::Interpreter "${MOTORS_ROOT}/tools/gen_robot_params.py"
            "${ROBOT_YAML}" "${GENERATED_DIR}/robot_params.h"
    DEPENDS "${ROBOT_YAML}" "${MOTORS_ROOT}/tools/gen_robot_params.py"
    COMMENT "Generating robot_params.h from robot.yaml")
add_custom_target(robot_params DEPENDS "${GENERATED_DIR}/robot_params.h")
add_library(robot_params_if INTERFACE)
target_include_directories(robot_params_if INTERFACE "${GENERATED_DIR}")
add_dependencies(robot_params_if robot_params)

add_subdirectory("${MOTORS_ROOT}/lib/core" "${CMAKE_CURRENT_BINARY_DIR}/motors_core")

if(NOT CMAKE_CROSSCOMPILING)
    add_library(board_model STATIC
        "${MOTORS_ROOT}/host/model/fake_mks.cpp"
        "${MOTORS_ROOT}/host/model/fake_mpu6050.cpp"
        "${MOTORS_ROOT}/host/model/fake_vl53l4cd.cpp"
        "${MOTORS_ROOT}/host/model/sim_board.cpp"
        "${MOTORS_ROOT}/host/model/sim_robot.cpp"
    )
    target_include_directories(board_model PUBLIC "${MOTORS_ROOT}/host/model")
    target_link_libraries(board_model PUBLIC core)
    target_compile_features(board_model PUBLIC cxx_std_17)
    target_compile_options(board_model PRIVATE -Wall -Wextra -Werror)
endif()
