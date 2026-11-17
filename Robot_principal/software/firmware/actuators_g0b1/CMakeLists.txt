cmake_minimum_required(VERSION 3.22)
# Fetched archives get the extraction time, so that a new checksum rebuilds.
if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()

# One project, two builds (see CMakePresets.json), as for the motor board:
#  - cross build (toolchain cmake/arm-none-eabi.cmake): the STM32G0B1 firmware;
#  - host build: the same logic library plus the unit and scenario tests, and
#    on Linux the board in real time on SocketCAN (host/, ADR-069).
project(actuators_g0b1 LANGUAGES C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# robot_params, the CAN catalogue codec, firmware_common, lib/core and the
# host model.
include(cmake/actuators_core.cmake)

if(CMAKE_CROSSCOMPILING)
    enable_language(ASM)
    include(cmake/stm32cube.cmake)
    add_subdirectory(lib/bsp)
    add_subdirectory(app)
else()
    option(ACTUATORS_COVERAGE "Instrument the host build for gcov" OFF)
    option(ACTUATORS_SANITIZE "Build the host tests with ASan and UBSan" OFF)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    enable_testing()
    add_subdirectory(host)
    add_subdirectory(tests)
endif()
