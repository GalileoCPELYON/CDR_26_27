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
    # The G0 archives' checksums are to pin from the first download of these
    # tags; until then the build says so.
    set(CMSIS_DEVICE_G0_TAG v1.4.4)
    set(CMSIS_DEVICE_G0_SHA256 "")
    set(HAL_G0_TAG v1.4.6)
    set(HAL_G0_SHA256 "")
    set(G0_DEVICE_HASH)
    set(G0_HAL_HASH)
    if(CMSIS_DEVICE_G0_SHA256)
        set(G0_DEVICE_HASH URL_HASH SHA256=${CMSIS_DEVICE_G0_SHA256})
    endif()
    if(HAL_G0_SHA256)
        set(G0_HAL_HASH URL_HASH SHA256=${HAL_G0_SHA256})
    endif()
    if(NOT CMSIS_DEVICE_G0_SHA256 OR NOT HAL_G0_SHA256)
        message(WARNING "cmsis_device_g0 ${CMSIS_DEVICE_G0_TAG} and stm32g0xx_hal_driver ${HAL_G0_TAG} "
                        "are fetched without a pinned checksum: pin them in cmake/stm32cube.cmake")
    endif()
    FetchContent_Declare(cmsis_device_g0
        URL https://github.com/STMicroelectronics/cmsis_device_g0/archive/refs/tags/${CMSIS_DEVICE_G0_TAG}.tar.gz
        ${G0_DEVICE_HASH})
    FetchContent_Declare(stm32g0xx_hal_driver
        URL https://github.com/STMicroelectronics/stm32g0xx_hal_driver/archive/refs/tags/${HAL_G0_TAG}.tar.gz
        ${G0_HAL_HASH})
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
