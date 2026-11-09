# Hardware-free logic, compiled for the STM32 and for the host tests.
add_library(core STATIC
    src/app.c
    src/approach.c
    src/app_link.c
    src/can_queue.c
    src/can_timing.c
    src/cli.c
    src/dock.c
    src/drive.c
    src/encoder.c
    src/envelope.c
    src/i2c_timing.c
    src/lease.c
    src/mks_client.c
    src/mks_servo42d.c
    src/motion.c
    src/mpu6050.c
    src/odometry.c
    src/selftest.c
    src/status_led.c
    src/tof.c
    src/vbat.c
    src/vl53l4cd.c
)
target_include_directories(core PUBLIC include)
target_compile_features(core PUBLIC c_std_11)
target_link_libraries(core PUBLIC robot_params_if can_catalog)
target_compile_options(core PRIVATE ${MOTORS_WARNINGS})
if(NOT CMAKE_CROSSCOMPILING)
    target_link_libraries(core PUBLIC m)
endif()
