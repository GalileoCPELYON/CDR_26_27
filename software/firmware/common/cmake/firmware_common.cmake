# What every STM32 board of the robot shares, for whichever build includes
# this file (a board's firmware project, cross or host, and on the PC the
# Gazebo system that runs a board in the simulation, ADR-054):
#
#  - the C standard and FIRMWARE_WARNINGS;
#  - can_catalog, the codec generated from catalog.yaml (ADR-048), into
#    ${CMAKE_CURRENT_BINARY_DIR}/generated, never committed;
#  - firmware_common: the CAN frame, its transmit queue and bit timing, and
#    the interrupt-safe ring (include/common/);
#  - src/syscalls.c, the newlib stubs of a firmware executable;
#  - FIRMWARE_COMMON_SOCKETCAN, the host's SocketCAN bus, and
#    FIRMWARE_COMMON_DATAGRAM, the simulated robot bus of a board in Gazebo
#    (ADR-054), both in FIRMWARE_COMMON_HOST_INCLUDE (host/), and
#    FIRMWARE_COMMON_TESTS, the tests of this library, for a board's host
#    build to compile.
include_guard(GLOBAL)

set(FIRMWARE_COMMON_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
cmake_path(NORMAL_PATH FIRMWARE_COMMON_ROOT)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(FIRMWARE_WARNINGS -Wall -Wextra -Wshadow -Wdouble-promotion -Wformat=2 -Wundef -Wconversion
    -Wno-sign-conversion -Werror)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(MAKE_DIRECTORY "${GENERATED_DIR}")

# The CAN catalogue is the single source of the Pi protocol (ADR-048): its C
# codec is generated here, never committed, by the same package the Pi runs.
set(CAN_CATALOG_PACKAGE "${FIRMWARE_COMMON_ROOT}/../../ros2_ws/src/galileo_can_catalog"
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
target_compile_options(can_catalog PRIVATE ${FIRMWARE_WARNINGS})
if(NOT CMAKE_CROSSCOMPILING)
    target_link_libraries(can_catalog PUBLIC m)
endif()

add_library(firmware_common STATIC
    "${FIRMWARE_COMMON_ROOT}/src/can_queue.c"
    "${FIRMWARE_COMMON_ROOT}/src/can_timing.c")
target_include_directories(firmware_common PUBLIC "${FIRMWARE_COMMON_ROOT}/include")
target_compile_features(firmware_common PUBLIC c_std_11)
target_compile_options(firmware_common PRIVATE ${FIRMWARE_WARNINGS})

set(FIRMWARE_COMMON_SOCKETCAN "${FIRMWARE_COMMON_ROOT}/host/socketcan.cpp")
set(FIRMWARE_COMMON_HOST_INCLUDE "${FIRMWARE_COMMON_ROOT}/host")
set(FIRMWARE_COMMON_SOCKETCAN_INCLUDE "${FIRMWARE_COMMON_HOST_INCLUDE}")
set(FIRMWARE_COMMON_DATAGRAM "${FIRMWARE_COMMON_ROOT}/host/datagram_bus.cpp")
set(FIRMWARE_COMMON_TESTS
    "${FIRMWARE_COMMON_ROOT}/tests/test_can_queue.cpp"
    "${FIRMWARE_COMMON_ROOT}/tests/test_can_timing.cpp"
    "${FIRMWARE_COMMON_ROOT}/tests/test_ring.cpp")
