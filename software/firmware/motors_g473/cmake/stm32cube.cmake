# ST CMSIS + HAL for the STM32G4, fetched at pinned versions (or taken from
# local clones: -DSTM32CUBE_G4_DIR=<dir containing the three repositories>).
include(FetchContent)

set(STM32CUBE_G4_DIR "" CACHE PATH "Local directory with cmsis_core, cmsis_device_g4, stm32g4xx_hal_driver")

if(STM32CUBE_G4_DIR)
    set(cmsis_core_SOURCE_DIR "${STM32CUBE_G4_DIR}/cmsis_core")
    set(cmsis_device_g4_SOURCE_DIR "${STM32CUBE_G4_DIR}/cmsis_device_g4")
    set(stm32g4xx_hal_driver_SOURCE_DIR "${STM32CUBE_G4_DIR}/stm32g4xx_hal_driver")
else()
    FetchContent_Declare(cmsis_core
        GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis_core.git
        GIT_TAG v5.9.0_20250520
        GIT_SHALLOW TRUE)
    FetchContent_Declare(cmsis_device_g4
        GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis_device_g4.git
        GIT_TAG v1.2.6
        GIT_SHALLOW TRUE)
    FetchContent_Declare(stm32g4xx_hal_driver
        GIT_REPOSITORY https://github.com/STMicroelectronics/stm32g4xx_hal_driver.git
        GIT_TAG v1.2.7
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(cmsis_core cmsis_device_g4 stm32g4xx_hal_driver)
endif()

set(HAL_DIR "${stm32g4xx_hal_driver_SOURCE_DIR}")
set(HAL_MODULES hal hal_adc hal_adc_ex hal_cortex hal_dma hal_dma_ex hal_exti hal_fdcan hal_flash
    hal_flash_ex hal_gpio hal_i2c hal_i2c_ex hal_iwdg hal_pwr hal_pwr_ex hal_rcc hal_rcc_ex hal_tim
    hal_tim_ex hal_uart hal_uart_ex ll_adc)
set(HAL_SOURCES)
foreach(m IN LISTS HAL_MODULES)
    list(APPEND HAL_SOURCES "${HAL_DIR}/Src/stm32g4xx_${m}.c")
endforeach()

add_library(stm32g4_hal STATIC
    ${HAL_SOURCES}
    "${cmsis_device_g4_SOURCE_DIR}/Source/Templates/system_stm32g4xx.c")
target_include_directories(stm32g4_hal SYSTEM PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/lib/bsp/include"   # stm32g4xx_hal_conf.h
    "${HAL_DIR}/Inc"
    "${cmsis_device_g4_SOURCE_DIR}/Include"
    "${cmsis_core_SOURCE_DIR}/Include"
    "${cmsis_core_SOURCE_DIR}/CMSIS/Core/Include")
target_compile_definitions(stm32g4_hal PUBLIC STM32G473xx USE_HAL_DRIVER USE_FULL_LL_DRIVER)

set(STM32_STARTUP "${cmsis_device_g4_SOURCE_DIR}/Source/Templates/gcc/startup_stm32g473xx.s")
