/* random programs: code from 0, data window 0xc00..0xeff off x30, literal pool at 0xf00,
 * tohost at 0xff8. See rvgen.py. */
OUTPUT_ARCH(riscv)
ENTRY(_start)
SECTIONS {
    .text 0x0 : { *(.text*) }
    _etext = .;
    .dwin 0xc00 : { *(.dwin) }
    .lit  0xf00 : { *(.lit) }
    _elit = .;
    /DISCARD/ : { *(.comment) *(.note*) *(.riscv.attributes) }
}
ASSERT(_etext <= 0xc00, "random program runs into the data window")
ASSERT(_elit <= 0xf80, "literal pool overflows")
