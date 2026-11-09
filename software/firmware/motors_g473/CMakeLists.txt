cmake_minimum_required(VERSION 3.22)
# Fetched archives get the extraction time, so that a new checksum rebuilds.
if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()

# One project, two builds (see CMakePresets.json):
#  - cross build (toolchain cmake/arm-none-eabi.cmake): the STM32G473 firmware;
#  - host build: the same logic library plus the unit and scenario tests, and
#    on Linux the board in real time on SocketCAN (host/, ADR-051).
project(motors_g473 LANGUAGES C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# The C standard, MOTORS_WARNINGS, robot_params, the CAN catalogue codec,
# lib/core and the host model: shared with the Gazebo system that runs the
# board in the simulation (ADR-054).
include(cmake/motors_core.cmake)

if(CMAKE_CROSSCOMPILING)
    enable_language(ASM)
    include(cmake/stm32cube.cmake)
    add_subdirectory(lib/bsp)
    add_subdirectory(app)
else()
    option(MOTORS_COVERAGE "Instrument the host build for gcov" OFF)
    option(MOTORS_SANITIZE "Build the host tests with ASan and UBSan" OFF)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    enable_testing()
    add_subdirectory(host)
    add_subdirectory(tests)
endif()
