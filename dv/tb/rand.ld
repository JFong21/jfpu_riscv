/* random programs: code from 0, data window 0x800..0xbff addressed off x30 */
OUTPUT_ARCH(riscv)
ENTRY(_start)
SECTIONS {
    .text 0x0 : { *(.text*) }
    _etext = .;
    /DISCARD/ : { *(.comment) *(.note*) *(.riscv.attributes) }
}
ASSERT(_etext <= 0x800, "random program runs into the data window")
