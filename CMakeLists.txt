# SPDX-License-Identifier: MIT
# OpenMDP — Top-level CMake build for host SDL2 simulator and STM32F103VCT6 firmware

cmake_minimum_required(VERSION 3.20)

project(openmdp LANGUAGES C CXX)

set(OPENMDP_TARGET "sim" CACHE STRING "Build target: sim or stm32")
set_property(CACHE OPENMDP_TARGET PROPERTY STRINGS "sim" "stm32")

# Shared platform-independent C++20 application, radio, config, and protocol library
file(GLOB OPENMDP_APP_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/app/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/radio/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/proto/*.cpp"
)

add_library(openmdp_app STATIC ${OPENMDP_APP_SOURCES})
target_include_directories(openmdp_app PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_features(openmdp_app PUBLIC cxx_std_20)
set_target_properties(openmdp_app PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)
target_compile_options(openmdp_app PRIVATE -Wall -Wextra)

if(OPENMDP_TARGET STREQUAL "stm32")
    set(OPENMDP_EMBEDDED_COMMON_FLAGS
        -ffunction-sections
        -fdata-sections
        -Os
        -flto
        -ffat-lto-objects
    )
    set(OPENMDP_EMBEDDED_CXX_ONLY_FLAGS
        -fno-exceptions
        -fno-rtti
        -fno-threadsafe-statics
        -fno-use-cxa-atexit
    )

    target_compile_options(openmdp_app PRIVATE
        ${OPENMDP_EMBEDDED_COMMON_FLAGS}
        $<$<COMPILE_LANGUAGE:CXX>:${OPENMDP_EMBEDDED_CXX_ONLY_FLAGS}>
    )

    set(OPENMDP_STM32_SOURCES "")
    include("${CMAKE_CURRENT_SOURCE_DIR}/bsp/stm32/CMakeLists.txt")

    if(NOT TARGET openmdp.elf)
        if(TARGET openmdp_bsp)
            get_target_property(_bsp_type openmdp_bsp TYPE)
            if(_bsp_type STREQUAL "OBJECT_LIBRARY")
                add_executable(openmdp.elf $<TARGET_OBJECTS:openmdp_bsp>)
            else()
                add_executable(openmdp.elf ${OPENMDP_STM32_SOURCES})
                target_link_libraries(openmdp.elf PRIVATE openmdp_bsp)
            endif()
        else()
            add_executable(openmdp.elf ${OPENMDP_STM32_SOURCES})
        endif()
    endif()

    target_link_libraries(openmdp.elf PRIVATE openmdp_app)
    target_include_directories(openmdp.elf PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${CMAKE_CURRENT_SOURCE_DIR}/bsp/stm32"
    )
    target_compile_features(openmdp.elf PRIVATE cxx_std_20)
    set_target_properties(openmdp.elf PROPERTIES
        CXX_STANDARD 20
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
        LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/linker/STM32F103VCT6_APP.ld"
    )
    target_compile_options(openmdp.elf PRIVATE
        -Wall
        -Wextra
        ${OPENMDP_EMBEDDED_COMMON_FLAGS}
        $<$<COMPILE_LANGUAGE:CXX>:${OPENMDP_EMBEDDED_CXX_ONLY_FLAGS}>
    )
    target_link_options(openmdp.elf PRIVATE
        -T "${CMAKE_CURRENT_SOURCE_DIR}/linker/STM32F103VCT6_APP.ld"
        -Wl,--gc-sections
        -Wl,-Map=${CMAKE_BINARY_DIR}/openmdp.map
        -Os
        -flto
        --specs=nano.specs
        --specs=nosys.specs
    )

    get_filename_component(_toolchain_bin_dir "${CMAKE_CXX_COMPILER}" DIRECTORY)
    if(CMAKE_OBJCOPY)
        set(OPENMDP_OBJCOPY "${CMAKE_OBJCOPY}")
    else()
        find_program(OPENMDP_OBJCOPY NAMES arm-none-eabi-objcopy HINTS "${_toolchain_bin_dir}" REQUIRED)
    endif()
    if(CMAKE_SIZE)
        set(OPENMDP_SIZE "${CMAKE_SIZE}")
    else()
        find_program(OPENMDP_SIZE NAMES arm-none-eabi-size HINTS "${_toolchain_bin_dir}" REQUIRED)
    endif()

    add_custom_command(TARGET openmdp.elf POST_BUILD
        COMMAND "${OPENMDP_OBJCOPY}" -O binary "$<TARGET_FILE:openmdp.elf>" "${CMAKE_BINARY_DIR}/openmdp.bin"
        COMMAND "${OPENMDP_OBJCOPY}" -O ihex "$<TARGET_FILE:openmdp.elf>" "${CMAKE_BINARY_DIR}/openmdp.hex"
        COMMAND "${OPENMDP_SIZE}" --format=berkeley "$<TARGET_FILE:openmdp.elf>"
        COMMENT "Generating openmdp.bin, openmdp.hex and reporting firmware size"
        VERBATIM
    )

elseif(OPENMDP_TARGET STREQUAL "sim")
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)

    add_executable(openmdp_sim
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/main_sdl.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/mock_radio.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/mock_usb.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/mock_config.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/mock_flash_log.cpp"
    )
    target_include_directories(openmdp_sim PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(openmdp_sim PRIVATE openmdp_app PkgConfig::SDL2)
    target_compile_features(openmdp_sim PRIVATE cxx_std_20)
    set_target_properties(openmdp_sim PROPERTIES
        CXX_STANDARD 20
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF
    )
    target_compile_options(openmdp_sim PRIVATE -Wall -Wextra)

    enable_testing()

    add_executable(openmdp_tests
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_core.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_radio.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_config.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_proto.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_flash_log.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_pairing.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sequence.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ui_safety.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/mock_radio.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/mock_usb.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/mock_config.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/sim/mock_flash_log.cpp"
    )
    target_include_directories(openmdp_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(openmdp_tests PRIVATE openmdp_app)
    target_compile_features(openmdp_tests PRIVATE cxx_std_20)
    set_target_properties(openmdp_tests PROPERTIES
        CXX_STANDARD 20
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF
    )
    target_compile_options(openmdp_tests PRIVATE -Wall -Wextra)

    add_test(NAME openmdp_core_tests COMMAND openmdp_tests)
    add_test(NAME openmdp_sim_screenshot_home
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view home --screenshot "${CMAKE_BINARY_DIR}/ctest_home.bmp"
    )
    add_test(NAME openmdp_sim_screenshot_focus_edit
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view focus --edit-delta 3 --screenshot "${CMAKE_BINARY_DIR}/ctest_focus_edit.bmp"
    )
    add_test(NAME openmdp_sim_screenshot_tools
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view tools --screenshot "${CMAKE_BINARY_DIR}/ctest_tools.bmp"
    )
    add_test(NAME openmdp_sim_screenshot_pairing
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view pairing --slot 4 --screenshot "${CMAKE_BINARY_DIR}/ctest_pairing.bmp"
    )
    add_test(NAME openmdp_sim_screenshot_pairing_confirm
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view pairing --slot 4 --pairing-demo confirm --screenshot "${CMAKE_BINARY_DIR}/ctest_pairing_confirm.bmp"
    )
    add_test(NAME openmdp_sim_screenshot_pairing_swap
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view pairing --slot 2 --pairing-demo swap --screenshot "${CMAKE_BINARY_DIR}/ctest_pairing_swap.bmp"
    )
    add_test(NAME openmdp_sim_screenshot_seq_focus
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view focus --demo-seq --ticks 120 --screenshot "${CMAKE_BINARY_DIR}/ctest_seq_focus.bmp"
    )
    add_test(NAME openmdp_sim_screenshot_soft_limits
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view tools --demo-limits --ticks 120 --screenshot "${CMAKE_BINARY_DIR}/ctest_soft_limits.bmp"
    )
    add_test(NAME openmdp_sim_screenshot_remote_lock
        COMMAND "${CMAKE_COMMAND}" -E env SDL_VIDEODRIVER=dummy
                $<TARGET_FILE:openmdp_sim> --view tools --demo-lock --ticks 120 --screenshot "${CMAKE_BINARY_DIR}/ctest_remote_lock.bmp"
    )

else()
    message(FATAL_ERROR "Invalid OPENMDP_TARGET='${OPENMDP_TARGET}'. Expected 'sim' or 'stm32'.")
endif()
