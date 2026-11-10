find_package(Git QUIET)
set(FW_VERSION "unknown")
# actuators_identity.firmware_build: the commit's first 32 bits, zero when unknown.
set(FW_BUILD "0")
if(GIT_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} describe --always --dirty --tags
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE FW_VERSION OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(NOT FW_VERSION)
        set(FW_VERSION "unknown")
    endif()
    execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse --short=8 HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE FW_COMMIT OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(FW_COMMIT MATCHES "^[0-9a-f]+$")
        set(FW_BUILD "0x${FW_COMMIT}")
    endif()
endif()

add_executable(actuators_g0b1 main.c ${FIRMWARE_COMMON_ROOT}/src/syscalls.c ${STM32_STARTUP})
target_link_libraries(actuators_g0b1 PRIVATE bsp core stm32g0_hal)
target_compile_definitions(actuators_g0b1 PRIVATE FW_VERSION="${FW_VERSION}" FW_BUILD=${FW_BUILD}u)
target_compile_options(actuators_g0b1 PRIVATE $<$<COMPILE_LANGUAGE:C>:${FIRMWARE_WARNINGS}>)
target_link_options(actuators_g0b1 PRIVATE
    -T${PROJECT_SOURCE_DIR}/linker/STM32G0B1RBTX_FLASH.ld
    -Wl,-Map=$<TARGET_FILE_DIR:actuators_g0b1>/actuators_g0b1.map)
set_target_properties(actuators_g0b1 PROPERTIES SUFFIX ".elf")

add_custom_command(TARGET actuators_g0b1 POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:actuators_g0b1> $<TARGET_FILE_DIR:actuators_g0b1>/actuators_g0b1.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:actuators_g0b1> $<TARGET_FILE_DIR:actuators_g0b1>/actuators_g0b1.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:actuators_g0b1>
    COMMENT "hex, bin and size")
