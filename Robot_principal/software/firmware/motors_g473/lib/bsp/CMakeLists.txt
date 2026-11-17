add_library(bsp STATIC
    src/bsp_adc.c
    src/bsp_clock.c
    src/bsp_encoder.c
    src/bsp_fdcan.c
    src/bsp_gpio.c
    src/bsp_i2c.c
    src/bsp_random.c
    src/bsp_system.c
    src/bsp_uart.c
)
target_include_directories(bsp PUBLIC include)
target_link_libraries(bsp PUBLIC core stm32g4_hal)
target_compile_options(bsp PRIVATE ${MOTORS_WARNINGS})
