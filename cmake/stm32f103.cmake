# SPDX-License-Identifier: MIT
# Clean-room CMake toolchain file for STM32F103VCT6 (OpenMDP)
# Uses an arm-none-eabi GCC toolchain with C++20 and newlib-nano (e.g., STM32CubeCLT GNU ARM 14.3.1).

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(STM32_TOOLCHAIN_DIR ""
    CACHE PATH "Optional directory containing arm-none-eabi-* binaries (auto-detected from PATH / STM32CubeCLT if empty)")

if(STM32_TOOLCHAIN_DIR)
    set(_openmdp_tc_dir "${STM32_TOOLCHAIN_DIR}")
else()
    file(GLOB _openmdp_cubeclt_bins
        "/opt/st/stm32cubeclt_*/GNU-tools-for-STM32/bin"
        "/Applications/STM32CubeCLT*/GNU-tools-for-STM32/bin"
    )
    if(_openmdp_cubeclt_bins)
        list(SORT _openmdp_cubeclt_bins ORDER DESCENDING)
    endif()
    # Search for arm-none-eabi-g++ (skips C-only distro toolchains lacking C++20/newlib-nano)
    find_program(_openmdp_arm_gxx
        NAMES arm-none-eabi-g++
        PATHS ${_openmdp_cubeclt_bins}
        NO_CMAKE_FIND_ROOT_PATH
    )
    if(NOT _openmdp_arm_gxx)
        message(FATAL_ERROR
            "Could not find arm-none-eabi-g++ in PATH or STM32CubeCLT install paths. "
            "Add an arm-none-eabi C++ toolchain to PATH or pass -DSTM32_TOOLCHAIN_DIR=/path/to/bin."
        )
    endif()
    get_filename_component(_openmdp_tc_dir "${_openmdp_arm_gxx}" DIRECTORY)
endif()

set(CMAKE_C_COMPILER   "${_openmdp_tc_dir}/arm-none-eabi-gcc")
set(CMAKE_CXX_COMPILER "${_openmdp_tc_dir}/arm-none-eabi-g++")
set(CMAKE_ASM_COMPILER "${_openmdp_tc_dir}/arm-none-eabi-gcc")
set(CMAKE_AR           "${_openmdp_tc_dir}/arm-none-eabi-gcc-ar"     CACHE FILEPATH "")
set(CMAKE_RANLIB       "${_openmdp_tc_dir}/arm-none-eabi-gcc-ranlib" CACHE FILEPATH "")
set(CMAKE_OBJCOPY      "${_openmdp_tc_dir}/arm-none-eabi-objcopy"    CACHE FILEPATH "")
set(CMAKE_OBJDUMP      "${_openmdp_tc_dir}/arm-none-eabi-objdump"    CACHE FILEPATH "")
set(CMAKE_SIZE         "${_openmdp_tc_dir}/arm-none-eabi-size"       CACHE FILEPATH "")
set(CMAKE_NM           "${_openmdp_tc_dir}/arm-none-eabi-nm"         CACHE FILEPATH "")

# Do not attempt to link host executables during CMake compiler tests
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(OPENMDP_CPU_FLAGS "-mcpu=cortex-m3 -mthumb -mfloat-abi=soft")
set(OPENMDP_COMMON_FLAGS "${OPENMDP_CPU_FLAGS} -ffunction-sections -fdata-sections -Os -flto")

set(CMAKE_C_FLAGS_INIT   "${OPENMDP_COMMON_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT "${OPENMDP_COMMON_FLAGS} -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit")
set(CMAKE_ASM_FLAGS_INIT "${OPENMDP_CPU_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS_INIT
    "${OPENMDP_CPU_FLAGS} -Os -flto -nostartfiles -Wl,--gc-sections")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
