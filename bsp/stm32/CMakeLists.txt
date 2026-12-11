# SPDX-License-Identifier: MIT
# STM32F103VCT6 clean-room BSP sources (included by top-level CMakeLists.txt
# when OPENMDP_TARGET=stm32).

list(APPEND OPENMDP_STM32_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/startup.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/clock.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/lcd_ili9341.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/input_io.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/spi_flash.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/w25q64_write.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/si24r1.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/usb_cdc.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/internal_flash.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/iwdg.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/main_stm32.cpp"
)
