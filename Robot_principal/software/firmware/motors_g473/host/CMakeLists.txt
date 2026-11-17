# The board on a PC (ADR-051): board_model, the simulated robot of the
# scenario tests, comes from cmake/motors_core.cmake; on Linux this adds the
# executable that runs lib/core in real time on SocketCAN.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(motors_host motors_host.cpp ${FIRMWARE_COMMON_SOCKETCAN})
    target_include_directories(motors_host PRIVATE ${FIRMWARE_COMMON_SOCKETCAN_INCLUDE})
    target_link_libraries(motors_host PRIVATE board_model)
    target_compile_options(motors_host PRIVATE -Wall -Wextra -Werror)
endif()
