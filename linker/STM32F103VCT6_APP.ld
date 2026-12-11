/*
 * SPDX-License-Identifier: MIT
 * OpenMDP Linker Script for STM32F103VCT6 (256 KiB Flash, 48 KiB SRAM)
 * Also binary-compatible with GD32F303VET6 (512 KiB Flash, 64 KiB SRAM).
 *
 * Flash Map:
 *   0x08000000 - 0x08007FFF : 32 KiB  Factory DFU Bootloader (NEVER TOUCH)
 *   0x08008000 - 0x0803BFFF : 208 KiB OpenMDP Application (this image)
 *   0x0803C000 - 0x0803C7FF : 2 KiB   Stock M01 Settings (READ-ONLY)
 *   0x0803C800 - 0x0803D7FF : 4 KiB   OpenMDP Settings / Calibration
 *   0x0803D800 - 0x0803FFFF : 10 KiB  Factory Boot Logo BMP (NEVER TOUCH)
 *
 * Bootloader V3.64D validates: (*(uint32_t *)0x08008000 & 0x2FFF0000) == 0x20000000.
 * Initial MSP = 0x2000C000 (48 KiB SRAM top), strictly < 0x20010000.
 */

ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08008000, LENGTH = 208K
    RAM   (rw) : ORIGIN = 0x20000000, LENGTH = 48K
}

_estack = ORIGIN(RAM) + LENGTH(RAM); /* 0x2000C000 */
_min_stack_size = 0x1000;            /* Reserve at least 4 KiB stack */

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.rodata)
        *(.rodata*)
        *(.glue_7)
        *(.glue_7t)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    .preinit_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } > FLASH

    .init_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        PROVIDE_HIDDEN(__init_array_end = .);
    } > FLASH

    .fini_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array*))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } > FLASH

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = _sbss;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = _ebss;
    } > RAM

    ._stack_check (NOLOAD) :
    {
        . = ALIGN(8);
        PROVIDE(end = .);
        PROVIDE(_end = .);
        . = . + _min_stack_size;
        . = ALIGN(8);
    } > RAM

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
    }
}

ASSERT((ORIGIN(FLASH) == 0x08008000), "App must start at 0x08008000")
ASSERT((_estack < 0x20010000), "Initial SP must be < 0x20010000 for V3.64D bootloader")
ASSERT((_sidata + SIZEOF(.data)) <= 0x0803C000, "App image exceeds 208 KiB flash limit")
