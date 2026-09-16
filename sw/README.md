# sw/

The startup code and linker script for programs that run on `rv32i_core` in a real
design. Copy this pattern into your own project, or point at these files from a
submodule - a board project consuming this core does the latter.

```
crt0.S    sets gp and sp, clears .bss, calls main, parks if main ever returns
link.ld   flat image at 0x0, stack at the top of RAM
```

Build one program:

```sh
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -Os \
    -ffreestanding -nostdlib -nostartfiles -fno-builtin \
    -T sw/link.ld sw/crt0.S myprog.c -o myprog.elf -lgcc
riscv64-unknown-elf-objcopy -O binary myprog.elf myprog.bin
python3 tools/bin2hex.py myprog.bin myprog.hex
```

`myprog.hex` is what `IMEM_HEXFILE`/`DMEM_HEXFILE` want. Pass it to both, or
`.rodata` and initialized globals read back as zero.

`LENGTH` in `link.ld` has to match the core's `IMEM_WORDS`/`DMEM_WORDS` (times 4,
they're word counts). It defaults to 4K, which is the core's default 1024 words.

MMIO registers live outside this image, at `IO_BASE` and up. Reach them through a
`volatile` pointer - `docs/integration.md` section 7 has the pattern.

`tests/env` is the other environment in this repo: same idea, but its `crt0.S`
reports pass/fail through a `tohost` word for the test harness. Use that one only
for tests that run under `tb_firmware`.
