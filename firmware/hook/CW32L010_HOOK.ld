ENTRY(tele_hook_entry)

MEMORY
{
  FLASH (rx) : ORIGIN = 0x0000C800, LENGTH = 0x3600
}

SECTIONS
{
  .text :
  {
    KEEP(*(.text.entry))
    *(.text*)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  /DISCARD/ :
  {
    *(.data*)
    *(.bss*)
    *(.ARM.attributes*)
    *(.comment*)
  }
}
