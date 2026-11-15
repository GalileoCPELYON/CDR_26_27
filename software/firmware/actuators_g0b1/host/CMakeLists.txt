# The board on a PC (ADR-069): board_model, the simulated mechanisms of the
# scenario tests, comes from cmake/actuators_core.cmake; on Linux this adds
# the executable that runs lib/core in real time on SocketCAN.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(actuators_host actuators_host.cpp ${FIRMWARE_COMMON_SOCKETCAN})
    target_include_directories(actuators_host PRIVATE ${FIRMWARE_COMMON_SOCKETCAN_INCLUDE})
    target_link_libraries(actuators_host PRIVATE board_model)
    target_compile_options(actuators_host PRIVATE -Wall -Wextra -Werror)
endif()
