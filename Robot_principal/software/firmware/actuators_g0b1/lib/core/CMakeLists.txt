# Hardware-free logic, compiled for the STM32 and for the host tests.
add_library(core STATIC
    src/app.c
    src/app_link.c
    src/ax12.c
    src/cli.c
    src/lift.c
    src/selftest.c
    src/supply.c
    src/tmc2209.c
    src/vacuum.c
)
target_include_directories(core PUBLIC include)
target_compile_features(core PUBLIC c_std_11)
target_link_libraries(core PUBLIC robot_params_if can_catalog firmware_common)
target_compile_options(core PRIVATE ${FIRMWARE_WARNINGS})
if(NOT CMAKE_CROSSCOMPILING)
    target_link_libraries(core PUBLIC m)
endif()
