# Integrating rv32i_core

How to drop this core into another project: getting the files, instantiating it,
hanging peripherals off its bus, and building firmware for it.

Everything here was exercised once against `v0.1.0` by building a separate project
that consumes this repo as a submodule, so the examples are copies of something that
actually ran, not sketches.

---

## 1. Get the files

```sh
cd my-project
git submodule add https://github.com/JFong21/jfpu_riscv.git ip/riscv-core
git -C ip/riscv-core checkout v0.1.0
```

Pin a tag. Ports and parameters are the contract, and anything that changes them gets
a version bump and a `CHANGELOG.md` entry, so a moving branch can break your build
without warning.

What you actually consume:

| path | what it is |
|---|---|
| `rv32i_core.f` | the 22 RTL files, dependency order. The whole core, nothing else |
| `rv32i_core.tcl` | sources that list into a Vivado design |
| `sw/` | `crt0.S` + `link.ld` for firmware |
| `tools/bin2hex.py` | ELF-to-hex step for the memory images |

`rtl/`, `tb/` and `tests/` are the core's own workspace. You don't need to reference
anything in them directly.

## 2. Wire it into your build

**Verilator**

```sh
verilator --cc --exe --build --top-module soc_top \
    -F ip/riscv-core/rv32i_core.f \
    rtl/my_stuff.sv rtl/soc_top.sv tb/tb_soc.cpp -o soc_sim
```

**`-F`, not `-f`.** The paths inside the list are relative to the list itself. `-F`
resolves them that way; `-f` resolves them against your working directory and fails
to find a single file.

**Vivado**

```tcl
source ip/riscv-core/rv32i_core.tcl
```

It resolves paths against its own location, so it works from any depth. Add your own
sources and constraints as usual, and set your top module.

**Anything else**: `rv32i_core.f` is one path per line, in dependency order (package
first). Prefix each line with the submodule path, or `cd` into it first.

`make filelist` in the core repo regenerates the list, and its `make test` fails if
the list is stale, so a newly added file can't silently go missing from your build.

## 3. Instantiate it

```systemverilog
logic        wb_cyc, wb_stb, wb_we, wb_ack, wb_stall;
logic [31:0] wb_adr, wb_dat_w, wb_dat_r;
logic [3:0]  wb_sel;

rv32i_core #(
    .IMEM_HEXFILE ("/abs/path/fw.hex"),
    .DMEM_HEXFILE ("/abs/path/fw.hex"),
    .IMEM_WORDS   (1024),
    .DMEM_WORDS   (1024),
    .IMEM_SYNC    (1),
    .DMEM_SYNC    (1),
    .IO_BASE      (32'h1000_0000),
    .IO_MASK      (32'hF000_0000)
) u_cpu (
    .clk        (clk     ),
    .rst_n      (rst_n   ),
    .wb_cyc_o   (wb_cyc  ),
    .wb_stb_o   (wb_stb  ),
    .wb_we_o    (wb_we   ),
    .wb_adr_o   (wb_adr  ),
    .wb_dat_o   (wb_dat_w),
    .wb_sel_o   (wb_sel  ),
    .wb_ack_i   (wb_ack  ),
    .wb_dat_i   (wb_dat_r),
    .wb_stall_i (wb_stall),
    .irq_ext_i  (1'b0    ),
    // JTAG debug, only used with DEBUG = 1 (docs/debug.md)
    .dbg_rst_n  (rst_n   ),
    .jtag_tck   (1'b0    ),
    .jtag_tms   (1'b0    ),
    .jtag_tdi   (1'b0    ),
    .jtag_tdo   (        ),
    .ndmreset_o (        )
);
```

### Parameters

| parameter | default | notes |
|---|---|---|
| `IMEM_HEXFILE` | `tests/hand_asm/program1.hex` | `$readmemh` image for instruction memory. Set it; the default is a test program |
| `DMEM_HEXFILE` | `""` | same image again, or `.rodata` and initialized globals read back as zero |
| `IMEM_WORDS` / `DMEM_WORDS` | 1024 | depth in 32-bit words. 1024 = 4 KiB |
| `IMEM_SYNC` / `DMEM_SYNC` | 0 | 0 = LUTRAM (combinational read), 1 = block RAM (registered read) |
| `IO_BASE` / `IO_MASK` | `0x1000_0000` / `0xF000_0000` | an address is MMIO when `(addr & IO_MASK) == IO_BASE` |
| `M_EXT` | 1 | the M extension (`rv32i_mdu`, [m_extension.md](m_extension.md)). 0 leaves it out: M encodings trap as illegal, and 4 DSPs and a few hundred LUTs come back |
| `DEBUG` | 0 | JTAG debug for OpenOCD + GDB ([debug.md](debug.md)). 1 builds the debug module and JTAG port |

`IMEM_SYNC`/`DMEM_SYNC` do not change behaviour or cycle counts — only what the
memories synthesize into. Block RAM is the right default on an FPGA; LUTRAM burns
LUTs but is handy for comparison. Both are tested in the core's suite.

### Ports

| port | dir | width | |
|---|---|---|---|
| `clk` | in | 1 | single clock, everything is posedge |
| `rst_n` | in | 1 | **asynchronous** assert, active low. Hold it until your clock is stable |
| `wb_cyc_o` | out | 1 | high for the whole transfer, including the ack cycle |
| `wb_stb_o` | out | 1 | one cycle per request, held while `wb_stall_i` is high |
| `wb_we_o` | out | 1 | 1 = write |
| `wb_adr_o` | out | 32 | byte address, low two bits always 0 |
| `wb_dat_o` | out | 32 | write data, already shifted onto its lanes |
| `wb_sel_o` | out | 4 | active byte lanes, for reads as well as writes |
| `wb_ack_i` | in | 1 | the cycle after the request is taken (free) or later (the core waits) |
| `wb_dat_i` | in | 32 | read data, in lane position |
| `wb_stall_i` | in | 1 | can't take the request this cycle; tie low if never needed |
| `dbg_rst_n` | in | 1 | resets the debug logic only (`DEBUG = 1`): the board's power-on reset, so the debugger stays attached while it resets the core. Never feed `ndmreset_o` back into it |
| `jtag_tck`, `jtag_tms`, `jtag_tdi` | in | 1 | JTAG from the adapter, asynchronous (sampled with `clk`: TCK at most clk/8, clk/16 on a board). Tie to 0 without `DEBUG` |
| `jtag_tdo` | out | 1 | JTAG to the adapter |
| `ndmreset_o` | out | 1 | the debugger resets the system: OR it into `rst_n` (the core's and your peripherals') |

## 4. Memory map

```
0x0000_0000 .. IMEM_WORDS*4    program, read by instruction fetch
0x0000_0000 .. DMEM_WORDS*4    data, read and written by loads and stores
IO_BASE     .. IO_BASE+...     MMIO, out the Wishbone port
```

Instruction and data memory are separate arrays that share an address space, which is
why the same hex goes into both. A data access to an address that isn't MMIO goes to
data memory, **aliased into its depth** — the upper address bits are dropped. Address
`0x1_0000` lands on data memory word 0 with the default 4 KiB. Keep your data inside
the mapped region, and keep MMIO outside it, which the `IO_BASE` default does.

A misaligned load or store (`lh`/`sh` at an odd address, `lw`/`sw` at one that isn't a
multiple of 4) traps, and so does a jump or taken branch to a target with bit 1 set (see
[interrupts.md](interrupts.md)); nothing of it reaches memory or the bus. An illegal
instruction traps (see [interrupts.md](interrupts.md)), so an all-zero word does too:
firmware that runs off the end of its code jumps to `mtvec`, which resets to 0.

The core's timer (`TIMER_EN=1`, the default) sits at `TIMER_BASE` = `0x1F00_0000`, inside
the IO window: those 64 KiB never reach the Wishbone port. Move it with `TIMER_BASE`, or
turn it off with `TIMER_EN=0` to give the window back to the bus.

## 5. The bus contract

A request is `stb` with `cyc` high. The core issues it from the MEM stage and consumes
the read data in WB. One access is in flight at a time.

**An ack on the very next cycle costs nothing**: the access is in WB by then, and the
pipeline never notices. That's what registers, GPIO and UART status/data registers do.
A slower slave has two ways to make the core wait, both Wishbone B4 pipelined:

- **`wb_stall_i`**: high while the slave can't take the request. `stb` (and the address,
  data, `sel`) stay up until a cycle with `stall_i` low, which is when the request is taken.
  `stall_i` is ignored while `stb` is low.
- **A late ack**: ack any number of cycles after the request was taken. `cyc` stays high
  until then, and no new `stb` goes out.

While it waits, the whole pipeline is frozen: each wait cycle costs exactly one cycle, and
nothing else changes (docs/interrupts.md, "Bus wait states"). There is no timeout, so
**ack every request**: a slave that never acks hangs the core. Drive `ack` and `stall_i`
from flops if you can: they go straight to the pipeline enables.

Back-to-back requests are normal: the core can issue a request every cycle, so a new
`stb` often lands in the same cycle as the previous transfer's ack. `cyc` stays high
across the run.

`wb_sel_o` is valid on reads as well as writes (`lb` sets one lane, `lh` two, `lw`
all four). The core does its own sign extension from the lanes you return, so a slave
can return the whole word and ignore `sel` on reads.

## 6. Writing a peripheral

This is the pattern — a register the CPU writes, a register the hardware writes:

```systemverilog
module myio (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        wb_cyc_i,
    input  logic        wb_stb_i,
    input  logic        wb_we_i,
    input  logic [31:0] wb_adr_i,
    input  logic [31:0] wb_dat_i,
    input  logic [3:0]  wb_sel_i,
    output logic        wb_ack_o,
    output logic [31:0] wb_dat_o,
    output logic        wb_stall_o,
    output logic [7:0]  leds
);

    logic [31:0] leds_reg, ticks;
    logic        req;
    logic [7:0]  off;

    assign req        = wb_cyc_i && wb_stb_i;
    assign off        = wb_adr_i[7:0];
    assign wb_stall_o = 1'b0;
    assign leds       = leds_reg[7:0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            leds_reg <= '0;
            ticks    <= '0;
            wb_ack_o <= 1'b0;
        end else begin
            ticks    <= ticks + 1;
            wb_ack_o <= req;                       // ack lands the cycle after the request
            if (req && wb_we_i && off == 8'h00)
                for (int i = 0; i < 4; i++)
                    if (wb_sel_i[i]) leds_reg[8*i +: 8] <= wb_dat_i[8*i +: 8];
        end
    end

    always_ff @(posedge clk) begin
        if (req && !wb_we_i) begin
            case (off)
                8'h00:   wb_dat_o <= leds_reg;
                8'h04:   wb_dat_o <= ticks;
                default: wb_dat_o <= 32'd0;        // unmapped acks and reads 0
            endcase
        end else begin
            wb_dat_o <= 32'd0;
        end
    end

endmodule
```

Rules worth repeating:

- **Ack every request**, including ones to offsets you don't implement. An
  unanswered request hangs the core, which looks like a CPU bug when it isn't.
- **Register both `ack` and `dat_o`** so they arrive together, one cycle after the
  request at the earliest. A memory with two cycles of read latency just acks a cycle
  later.
- **Honour `sel` on writes**, or `sb`/`sh` will clobber the whole register.
- Decode only as many address bits as you need. With one slave, `adr[7:0]` is plenty.

More than one peripheral means an address decoder that muxes `dat_o`/`ack` back (and ORs
the `stall` of the selected slave, if any slave uses it).

## 7. Firmware

Build against `sw/` in the core, which has no test-harness hooks:

```make
CORE   := ip/riscv-core
CFLAGS := -march=rv32im_zicsr -mabi=ilp32 -Os -ffreestanding -nostdlib -nostartfiles \
          -fno-builtin -ffunction-sections -fdata-sections -Wall -Wextra
LDFLAGS := -T $(CORE)/sw/link.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments

fw/app.hex: fw/app.c $(CORE)/sw/crt0.S $(CORE)/sw/link.ld
	$(RISCV)gcc $(CFLAGS) $(LDFLAGS) $(CORE)/sw/crt0.S $< -o fw/app.elf -lgcc
	$(RISCV)objcopy -O binary fw/app.elf fw/app.bin
	python3 $(CORE)/tools/bin2hex.py fw/app.bin $@
```

Needs `gcc-riscv64-unknown-elf`. `crt0.S` sets `gp`/`sp`, clears `.bss`, calls
`main`, and parks if `main` returns.

Reach registers through a `volatile` pointer:

```c
#define IO_BASE  0x10000000u
#define LEDS     (*(volatile uint32_t*)(IO_BASE + 0x00))
#define TICKS    (*(volatile uint32_t*)(IO_BASE + 0x04))

void main(void) {
    LEDS = 0xa5;
    uint32_t t = TICKS;
    for (;;) { /* ... */ }
}
```

Things that bite:

- **`LENGTH` in `sw/link.ld` must match `IMEM_WORDS`/`DMEM_WORDS` × 4.** It's 4K by
  default. Linker `ASSERT`s catch an overflow at link time rather than at runtime.
- **Pass the same hex to both memories.** `DMEM_HEXFILE` empty means string literals,
  lookup tables and initialized globals read back as zero — and only on hardware,
  since a simulation testbench often loads both itself.
- **Build for `rv32im`** to use the M extension: `*` is a 5-cycle `mul`, `/` and `%` a
  36-cycle `div`/`rem`. A core built with `M_EXT=0` needs `-march=rv32i_zicsr`, and then
  they are libgcc calls (they work, just slowly).
- **`irq_ext_i` must come straight from a flop** and drop on the edge that takes the
  acknowledging access (see [interrupts.md](interrupts.md)). Tie it to `1'b0` if unused.
- **Firmware that uses CSRs needs `_zicsr` in its `-march`.**
- Take the delay loops in the examples as they are: a `volatile` counter, so `-Os`
  can't delete them.

## 8. Synthesis notes

- **Clock**: one domain, everything posedge. No internal clock gating.
- **Reset**: asynchronous assert, active low, and it must be held until the clock is
  running. Off an MMCM, `rst_n & locked` is the usual thing.
- **Memory init**: `$readmemh` runs at elaboration, so Vivado bakes the program into
  the bitstream — no bootloader needed. **The path must resolve from wherever
  synthesis runs**, which is usually not your repo root, so use an absolute path. If
  it fails, memory is all zeros, which decodes as inert instructions: the core runs
  and does nothing at all. Check the synthesis log for the `$readmemh` message.
- **Fmax**: on an XC7A100T with LUTRAM, the worst path was the EX-stage branch
  resolution into the ID/EX flush, missing 100 MHz by 0.195 ns before the dedicated
  branch comparator landed. The block RAM configurations haven't been through Vivado
  yet. Budget for something under 100 MHz until you've run your own timing report,
  and use a slower clock from an MMCM if it doesn't close.
- Two 1024×32 memories are two block RAMs with `*_SYNC=1`, or a few thousand LUTs
  with 0.

## 9. What you don't get

Only machine mode: no S/U modes, PMP or PLIC. No hardware misaligned accesses (they trap).
No caches or MMU. Branch prediction is a 32-entry branch target buffer for branches and `jal`
(`docs/branch_prediction.md`): `jalr`/`ret` is not predicted, and a mispredicted or unknown taken
branch costs two flushed slots. Busy-wait delay loops run faster with it: time anything that
must be exact with `mtime`. One bus access in flight at a time, and no bus timeout or error. The JTAG debug module (`DEBUG = 1`, docs/debug.md) has no program buffer and two hardware triggers.

## 10. Checking your integration

The quickest smoke test is the one in the example: have firmware write a register,
read it back, compare, and drive an LED pattern only if it matched. That covers the
write path, the read path, the decoder and the ack timing in one go.

If nothing happens at all, in order: the `$readmemh` path, then whether your slave
acks every request, then whether reset was released after the clock was
stable.

The core's own `make test` covers the pipeline, the memories and the bus master
(`tests/asm/mmio.S`, plus protocol checks in `tb_firmware.cpp`). It can't cover your
peripheral or your address decoding — that part is yours.
