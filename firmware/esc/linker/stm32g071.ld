/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * STM32G071 (Cortex-M0+ @ 64 MHz): 128 KB flash, 36 KB SRAM (32 KB with parity).
 *
 * Standalone freestanding linker layout for link verification and bring-up.
 * Not yet flashed or validated on physical ESC hardware.
 */

ENTRY(Reset_Handler)

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 36K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);
_min_stack_size = 2K;

SECTIONS
{
  .isr_vector : {
    . = ALIGN(4);
    _svector = .;
    KEEP(*(.isr_vector))
    . = ALIGN(4);
    _evector = .;
  } >FLASH

  .text : {
    . = ALIGN(4);
    *(.text*)
    . = ALIGN(4);
  } >FLASH

  .rodata : {
    . = ALIGN(4);
    *(.rodata*)
    . = ALIGN(4);
    _etext = .;
  } >FLASH

  _sidata = LOADADDR(.data);

  .data : {
    . = ALIGN(4);
    _sdata = .;
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  .bss (NOLOAD) : {
    . = ALIGN(4);
    _sbss = .;
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } >RAM

  /DISCARD/ : {
    *(.comment)
    *(.ARM.exidx*)
    *(.ARM.extab*)
    *(.note.gnu.build-id)
  }
}

_flash_used = (LOADADDR(.data) + SIZEOF(.data)) - ORIGIN(FLASH);
_ram_used = _ebss - ORIGIN(RAM);

ASSERT(SIZEOF(.isr_vector) > 0, "missing .isr_vector section")
ASSERT(_flash_used <= LENGTH(FLASH), "STM32G071 image exceeds 128 KB flash")
ASSERT(_ram_used + _min_stack_size <= LENGTH(RAM),
       "STM32G071 static RAM leaves less than 2 KB stack headroom")
