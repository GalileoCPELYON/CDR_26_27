# The board's logic, for whichever build includes this file: the firmware
# project itself (cross or host), and on the PC the Gazebo system of
# galileo_sim_motors, which runs the same lib/core in the simulation (ADR-054).
#
# Defines robot_params_if (robot_params.h from robot.yaml), can_catalog (the
# codec generated from catalog.yaml) and core; when not cross-compiling, also
# board_model (host/model: the board without its robot). Generated files go
# to ${CMAKE_CURRENT_BINARY_DIR}/generated.

set(MOTORS_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
cmake_path(NORMAL_PATH MOTORS_ROOT)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(MOTORS_WARNINGS -Wall -Wextra -Wshadow -Wdouble-promotion -Wformat=2 -Wundef -Wconversion
    -Wno-sign-conversion -Werror)

# robot.yaml stays the single source of truth for the geometry.
set(ROBOT_YAML "${MOTORS_ROOT}/../../ros2_ws/src/galileo_config/config/robot.yaml"
    CACHE FILEPATH "robot.yaml providing the odometry geometry")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(MAKE_DIRECTORY "${GENERATED_DIR}")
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

# The CAN catalogue is the single source of the Pi protocol (ADR-048): its C
# codec is generated here, never committed, by the same package the Pi runs.
set(CAN_CATALOG_PACKAGE "${MOTORS_ROOT}/../../ros2_ws/src/galileo_can_catalog"
    CACHE PATH "galileo_can_catalog source package")
set(CAN_CATALOG_YAML "${CAN_CATALOG_PACKAGE}/config/catalog.yaml"
    CACHE FILEPATH "catalog.yaml the firmware speaks")
file(GLOB CAN_CATALOG_SOURCES CONFIGURE_DEPENDS "${CAN_CATALOG_PACKAGE}/galileo_can_catalog/*.py")
add_custom_command(
    OUTPUT "${GENERATED_DIR}/can_catalog.h" "${GENERATED_DIR}/can_catalog.c"
    COMMAND ${CMAKE_COMMAND} -E env "PYTHONPATH=${CAN_CATALOG_PACKAGE}"
            ${Python3_EXECUTABLE} -m galileo_can_catalog.cli --catalog "${CAN_CATALOG_YAML}"
            generate-c "${GENERATED_DIR}"
    DEPENDS "${CAN_CATALOG_YAML}" ${CAN_CATALOG_SOURCES}
    COMMENT "Generating the CAN catalogue codec from catalog.yaml")
add_library(can_catalog STATIC "${GENERATED_DIR}/can_catalog.c")
target_include_directories(can_catalog PUBLIC "${GENERATED_DIR}")
target_compile_features(can_catalog PUBLIC c_std_11)
target_compile_options(can_catalog PRIVATE ${MOTORS_WARNINGS})
if(NOT CMAKE_CROSSCOMPILING)
    target_link_libraries(can_catalog PUBLIC m)
endif()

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
