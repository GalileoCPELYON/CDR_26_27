# The actuator board's logic, for whichever build includes this file: the
# firmware project itself, cross or host.
#
# Defines robot_params_if (robot_params.h from robot.yaml) and core, over
# can_catalog and firmware_common (common/cmake/firmware_common.cmake); when
# not cross-compiling, also board_model (host/model: the board with simulated
# mechanisms). Generated files go to ${CMAKE_CURRENT_BINARY_DIR}/generated.

set(ACTUATORS_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
cmake_path(NORMAL_PATH ACTUATORS_ROOT)

include("${ACTUATORS_ROOT}/../common/cmake/firmware_common.cmake")

# robot.yaml stays the single source of truth for the strokes and speeds of
# the lift and the plate (robot.actuators).
set(ROBOT_YAML "${ACTUATORS_ROOT}/../../ros2_ws/src/galileo_config/config/robot.yaml"
    CACHE FILEPATH "robot.yaml providing the actuators")
add_custom_command(
    OUTPUT "${GENERATED_DIR}/robot_params.h"
    COMMAND Python3::Interpreter "${ACTUATORS_ROOT}/tools/gen_robot_params.py"
            "${ROBOT_YAML}" "${GENERATED_DIR}/robot_params.h"
    DEPENDS "${ROBOT_YAML}" "${ACTUATORS_ROOT}/tools/gen_robot_params.py"
    COMMENT "Generating robot_params.h from robot.yaml")
add_custom_target(robot_params DEPENDS "${GENERATED_DIR}/robot_params.h")
add_library(robot_params_if INTERFACE)
target_include_directories(robot_params_if INTERFACE "${GENERATED_DIR}")
add_dependencies(robot_params_if robot_params)

add_subdirectory("${ACTUATORS_ROOT}/lib/core" "${CMAKE_CURRENT_BINARY_DIR}/actuators_core")

if(NOT CMAKE_CROSSCOMPILING)
    add_library(board_model STATIC
        "${ACTUATORS_ROOT}/host/model/fake_ax12.cpp"
        "${ACTUATORS_ROOT}/host/model/fake_tmc2209.cpp"
        "${ACTUATORS_ROOT}/host/model/sim_board.cpp"
    )
    target_include_directories(board_model PUBLIC "${ACTUATORS_ROOT}/host/model")
    target_link_libraries(board_model PUBLIC core)
    target_compile_features(board_model PUBLIC cxx_std_17)
    target_compile_options(board_model PRIVATE -Wall -Wextra -Werror)
endif()
