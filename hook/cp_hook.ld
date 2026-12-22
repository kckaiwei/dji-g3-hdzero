/* SPDX-License-Identifier: MIT
 * Sparrow2 CP Cortex-M7 volatile hook linker script (Goggles 3 fw 01.00.1600).
 * Code + rodata live in free CP ITCM (0x0006e500..0x0006ffff, 6,912 B).
 * Private .bss lives in LK SRAM at 0x611fe000 (4 KiB, cached WB via CP MPU R12).
 * Shared control block lives at 0x611ff000 (4 KiB, Non-Cacheable via CP MPU R13).
 */
ENTRY(cp_hook_idle)

MEMORY
{
    CP_ITCM (rx) : ORIGIN = 0x0006e500, LENGTH = 0x1b00
    CP_RAM  (rw) : ORIGIN = 0x611fe000, LENGTH = 4K
}

SECTIONS
{
    .text : {
        KEEP(*(.text.entry))
        *(.text .text.*)
        *(.rodata .rodata.*)
    } > CP_ITCM

    .bss (NOLOAD) : {
        __cp_bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        __cp_bss_end = .;
    } > CP_RAM

    .cp_stack (NOLOAD) : ALIGN(8) {
        *(.cp_stack)
    } > CP_RAM

    /DISCARD/ : {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
