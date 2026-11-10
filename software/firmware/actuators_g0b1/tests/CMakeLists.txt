include(FetchContent)

find_package(GTest 1.12 QUIET)
if(NOT GTest_FOUND)
    # Pinned by checksum, not only by tag: a tag moved upstream fails the build.
    FetchContent_Declare(googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
        URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
endif()

if(ACTUATORS_COVERAGE)
    target_compile_options(core PRIVATE --coverage -O0)
    target_link_options(core PUBLIC --coverage)
endif()
if(ACTUATORS_SANITIZE)
    set(SAN_FLAGS -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
    target_compile_options(core PRIVATE ${SAN_FLAGS})
    target_link_options(core PUBLIC ${SAN_FLAGS})
    target_compile_options(board_model PRIVATE ${SAN_FLAGS})
endif()

add_executable(core_tests
    test_ax12.cpp
    test_cli.cpp
    test_lift.cpp
    test_pi_link.cpp
    test_selftest.cpp
    test_tmc2209.cpp
    test_vacuum.cpp
)
target_include_directories(core_tests PRIVATE support)
target_link_libraries(core_tests PRIVATE board_model GTest::gtest_main)
target_compile_options(core_tests PRIVATE -Wall -Wextra -Werror)
if(ACTUATORS_SANITIZE)
    target_compile_options(core_tests PRIVATE ${SAN_FLAGS})
endif()

include(GoogleTest)
gtest_discover_tests(core_tests)
