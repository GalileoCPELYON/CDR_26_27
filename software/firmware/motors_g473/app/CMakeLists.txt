find_package(Git QUIET)
set(FW_VERSION "unknown")
if(GIT_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} describe --always --dirty --tags
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE FW_VERSION OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(NOT FW_VERSION)
        set(FW_VERSION "unknown")
    endif()
endif()

add_executable(motors_g473 main.c syscalls.c ${STM32_STARTUP})
target_link_libraries(motors_g473 PRIVATE bsp core stm32g4_hal)
target_compile_definitions(motors_g473 PRIVATE FW_VERSION="${FW_VERSION}")
target_compile_options(motors_g473 PRIVATE $<$<COMPILE_LANGUAGE:C>:${MOTORS_WARNINGS}>)
target_link_options(motors_g473 PRIVATE
    -T${PROJECT_SOURCE_DIR}/linker/STM32G473RCTX_FLASH.ld
    -Wl,-Map=$<TARGET_FILE_DIR:motors_g473>/motors_g473.map)
set_target_properties(motors_g473 PROPERTIES SUFFIX ".elf")

add_custom_command(TARGET motors_g473 POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:motors_g473> $<TARGET_FILE_DIR:motors_g473>/motors_g473.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:motors_g473> $<TARGET_FILE_DIR:motors_g473>/motors_g473.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:motors_g473>
    COMMENT "hex, bin and size")
