/* link.ld - flat 4 KiB image for the jfpu_riscv core
 *
 * instr_mem and data_mem are separate arrays but share one address space,
 * and the loader writes the same image into both. Text has to stay inside
 * instr_mem's depth; everything else is read and written through data_mem.
 */

OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY {
    RAM (rwx) : ORIGIN = 0x00000000, LENGTH = 4K
}

_stack_top = 0x00000ff0;

SECTIONS {
    .text : ALIGN(4) {
        KEEP(*(.text.init))
        *(.text .text.*)
    } > RAM
    _etext = .;

    .rodata : ALIGN(4) {
        *(.rodata .rodata.*)
        *(.srodata .srodata.*)
    } > RAM

    .data : ALIGN(4) {
        PROVIDE(__global_pointer$ = . + 0x800);
        *(.data .data.*)
        *(.sdata .sdata.*)
    } > RAM

    .bss (NOLOAD) : ALIGN(4) {
        _bss_start = .;
        *(.bss .bss.*)
        *(.sbss .sbss.*)
        *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > RAM

    _end = .;

    /DISCARD/ : { *(.comment) *(.note*) *(.riscv.attributes) *(.eh_frame*) }
}

/* the tohost word and the stack live at the top of data_mem */
ASSERT(_etext <= 0x00001000, "text overflows instr_mem")
ASSERT(_end <= 0x00000f00, "image runs into the stack")
