# ST CMSIS + HAL for the STM32G0, fetched at pinned versions, each archive
# checked against its checksum: a tag moved upstream fails the build (or taken
# from local clones: -DSTM32CUBE_G0_DIR=<dir containing the three repositories>).
include(FetchContent)

set(STM32CUBE_G0_DIR "" CACHE PATH "Local directory with cmsis_core, cmsis_device_g0, stm32g0xx_hal_driver")

if(STM32CUBE_G0_DIR)
    set(cmsis_core_SOURCE_DIR "${STM32CUBE_G0_DIR}/cmsis_core")
    set(cmsis_device_g0_SOURCE_DIR "${STM32CUBE_G0_DIR}/cmsis_device_g0")
    set(stm32g0xx_hal_driver_SOURCE_DIR "${STM32CUBE_G0_DIR}/stm32g0xx_hal_driver")
else()
    # The same CMSIS core as the motor board.
    FetchContent_Declare(cmsis_core
        URL https://github.com/STMicroelectronics/cmsis_core/archive/refs/tags/v5.9.0_20250520.tar.gz
        URL_HASH SHA256=da3e50301da157f322dba1d63bab3851c7ac8d793e3b13d7f621270d130aebd3)
    FetchContent_Declare(cmsis_device_g0
        URL https://github.com/STMicroelectronics/cmsis_device_g0/archive/refs/tags/v1.4.4.tar.gz
        URL_HASH SHA256=f0b23d0c90220b43894105d7f58e15d4b7a0bd99fa7d19b9086582b7a4d256df)
    FetchContent_Declare(stm32g0xx_hal_driver
        URL https://github.com/STMicroelectronics/stm32g0xx_hal_driver/archive/refs/tags/v1.4.6.tar.gz
        URL_HASH SHA256=d55c2c782e9aea7a8d8c9d43d09f38a2c82e4bc7f63e041170dfa0d1f57074bc)
    FetchContent_MakeAvailable(cmsis_core cmsis_device_g0 stm32g0xx_hal_driver)
endif()

set(HAL_DIR "${stm32g0xx_hal_driver_SOURCE_DIR}")
set(HAL_MODULES hal hal_adc hal_adc_ex hal_cortex hal_dma hal_dma_ex hal_exti hal_fdcan hal_flash
    hal_flash_ex hal_gpio hal_iwdg hal_pwr hal_pwr_ex hal_rcc hal_rcc_ex hal_uart hal_uart_ex)
set(HAL_SOURCES)
foreach(m IN LISTS HAL_MODULES)
    list(APPEND HAL_SOURCES "${HAL_DIR}/Src/stm32g0xx_${m}.c")
endforeach()

# The HAL configuration is ST's template as shipped (every module header
# enabled, HSE 8 MHz as Y1): only the modules above are compiled.
set(HAL_CONF_DIR "${CMAKE_CURRENT_BINARY_DIR}/hal_conf")
configure_file("${HAL_DIR}/Inc/stm32g0xx_hal_conf_template.h" "${HAL_CONF_DIR}/stm32g0xx_hal_conf.h" COPYONLY)

add_library(stm32g0_hal STATIC
    ${HAL_SOURCES}
    "${cmsis_device_g0_SOURCE_DIR}/Source/Templates/system_stm32g0xx.c")
target_include_directories(stm32g0_hal SYSTEM PUBLIC
    "${HAL_CONF_DIR}"
    "${HAL_DIR}/Inc"
    "${cmsis_device_g0_SOURCE_DIR}/Include"
    "${cmsis_core_SOURCE_DIR}/Include"
    "${cmsis_core_SOURCE_DIR}/CMSIS/Core/Include")
target_compile_definitions(stm32g0_hal PUBLIC STM32G0B1xx USE_HAL_DRIVER)

set(STM32_STARTUP "${cmsis_device_g0_SOURCE_DIR}/Source/Templates/gcc/startup_stm32g0b1xx.s")
