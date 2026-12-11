# SPDX-License-Identifier: MIT
# Clean-room CMake toolchain file for STM32F103VCT6 (OpenMDP)
# Uses STM32CubeCLT GNU ARM 14.3.1 (includes C++20 and newlib-nano)

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(STM32_TOOLCHAIN_DIR "/opt/st/stm32cubeclt_1.21.0/GNU-tools-for-STM32/bin"
    CACHE PATH "Path to arm-none-eabi toolchain binaries")

set(CMAKE_C_COMPILER   "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-gcc")
set(CMAKE_CXX_COMPILER "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-g++")
set(CMAKE_ASM_COMPILER "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-gcc")
set(CMAKE_AR           "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-gcc-ar"     CACHE FILEPATH "")
set(CMAKE_RANLIB       "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-gcc-ranlib" CACHE FILEPATH "")
set(CMAKE_OBJCOPY      "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-objcopy"    CACHE FILEPATH "")
set(CMAKE_OBJDUMP      "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-objdump"    CACHE FILEPATH "")
set(CMAKE_SIZE         "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-size"       CACHE FILEPATH "")
set(CMAKE_NM           "${STM32_TOOLCHAIN_DIR}/arm-none-eabi-nm"         CACHE FILEPATH "")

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
