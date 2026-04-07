ENTRY(reset)
MEMORY {
    flash (rx) : ORIGIN = 0x08000000, LENGTH = 1024K
    ram (rw) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS {
    .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > flash
    .bss (NOLOAD) : { *(.bss*) } > ram
    .data : { *(.data*) } > ram
    ASSERT(SIZEOF(.data) == 0, "Reset has no initialized data copy")
}
