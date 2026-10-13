# The board on a PC (ADR-051): the simulated robot of the scenario tests, and
# on Linux the executable that runs lib/core in real time on SocketCAN.
add_library(board_model STATIC
    model/fake_mks.cpp
    model/fake_mpu6050.cpp
    model/sim_robot.cpp
)
target_include_directories(board_model PUBLIC model)
target_link_libraries(board_model PUBLIC core)
target_compile_options(board_model PRIVATE -Wall -Wextra -Werror)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(motors_host motors_host.cpp socketcan.cpp)
    target_link_libraries(motors_host PRIVATE board_model)
    target_compile_options(motors_host PRIVATE -Wall -Wextra -Werror)
endif()
