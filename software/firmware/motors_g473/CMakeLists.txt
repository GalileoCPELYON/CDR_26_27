cmake_minimum_required(VERSION 3.22)

# One project, two builds (see CMakePresets.json):
#  - cross build (toolchain cmake/arm-none-eabi.cmake): the STM32G473 firmware;
#  - host build: the same logic library plus the unit and scenario tests.
project(motors_g473 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(MOTORS_WARNINGS -Wall -Wextra -Wshadow -Wdouble-promotion -Wformat=2 -Wundef -Wconversion
    -Wno-sign-conversion -Werror)

# robot.yaml stays the single source of truth for the geometry.
set(ROBOT_YAML "${CMAKE_CURRENT_SOURCE_DIR}/../../ros2_ws/src/galileo_config/config/robot.yaml"
    CACHE FILEPATH "robot.yaml providing the odometry geometry")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(MAKE_DIRECTORY "${GENERATED_DIR}")
add_custom_command(
    OUTPUT "${GENERATED_DIR}/robot_params.h"
    COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_robot_params.py"
            "${ROBOT_YAML}" "${GENERATED_DIR}/robot_params.h"
    DEPENDS "${ROBOT_YAML}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_robot_params.py"
    COMMENT "Generating robot_params.h from robot.yaml")
add_custom_target(robot_params DEPENDS "${GENERATED_DIR}/robot_params.h")
add_library(robot_params_if INTERFACE)
target_include_directories(robot_params_if INTERFACE "${GENERATED_DIR}")
add_dependencies(robot_params_if robot_params)

add_subdirectory(lib/core)

if(CMAKE_CROSSCOMPILING)
    enable_language(ASM)
    include(cmake/stm32cube.cmake)
    add_subdirectory(lib/bsp)
    add_subdirectory(app)
else()
    option(MOTORS_COVERAGE "Instrument the host build for gcov" OFF)
    option(MOTORS_SANITIZE "Build the host tests with ASan and UBSan" OFF)
    enable_testing()
    add_subdirectory(tests)
endif()
