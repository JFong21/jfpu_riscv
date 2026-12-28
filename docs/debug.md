# JTAG debug (DEBUG = 1)

With `DEBUG = 1` the core has a RISC-V debug module behind a JTAG port, built to the
**RISC-V External Debug Support spec 0.13.2**, so stock **OpenOCD** and **GDB** debug the
firmware the way they debug any RISC-V chip: halt, resume, single-step, breakpoints and
watchpoints, read and write any register, CSR or memory location, load a program, reset.
`DEBUG = 0` (the default) builds none of it.

```
 GDB --(TCP 3333)--> OpenOCD --(JTAG: adapter on pins, or remote_bitbang in simulation)-->
     rv32i_dtm (TAP: IDCODE, dtmcs, dmi) --DMI--> rv32i_dm (Debug Module)
         |-- run control, abstract register access --> rv32i_datapath (dbg_* port)
         `-- system bus access --> rv32i_core's data bus (RAM, timer, Wishbone)
```

## Try it

```
make debug-test        # builds tb/tb_debug.cpp (core + JTAG over remote_bitbang), starts it,
                       # starts OpenOCD (tests/debug/openocd.cfg), runs GDB (tests/debug/gdb_test.py)
```

`tests/debug/run_gdb_test.sh` does the work; it prints `GDB TEST PASS (24 checks)` at the
end. The checks: reset and halt at pc 0, `load` an ELF over JTAG and `compare-sections`,
software breakpoint, `continue`, `stepi`, `next`, `finish`, read and write registers and
memory (also an I/O register on Wishbone), `hbreak` (hardware breakpoint), `watch` and
`rwatch` (hardware watchpoints), halt and resume from OpenOCD while the program runs, and
reading `dcsr`, `misa`, `mscratch`.

To drive it by hand: `make debug-sim` in one terminal (the simulation waits on port 9824),
then `openocd -f tests/debug/openocd.cfg` and
`gdb-multiarch tests/build/gdb_demo.elf -ex "target extended-remote :3333"`.

On a board, connect any OpenOCD JTAG adapter to the four pins and replace the
`remote_bitbang` lines of `openocd.cfg` with the adapter's interface config (the SoC's
guide 36 has a Pmod wiring and config for the Nexys A7). Keep TCK at or below clk/8; on a
board, aim for clk/16 or slower (6 MHz at 100 MHz), because TDO changes about three clk cycles
after TCK falls, plus pad and cable delay, and the adapter samples it on the next rising edge.

## What it supports

| | |
|---|---|
| Run control | halt, resume, single-step (`dcsr.step`, `stepie = 0`: no interrupts while stepping), `ndmreset` (resets the core and, in a SoC, the fabric; not the debug logic) |
| Halt causes (`dcsr.cause`) | ebreak (1, with `dcsr.ebreakm`), trigger (2), haltreq (3), step (4) |
| Registers | abstract command Access Register, 32-bit: x0-x31 and every CSR, incl. `dcsr`, `dpc`, `tselect`, `tdata1`, `tdata2`, `tinfo`. No program buffer |
| Memory | System Bus Access, 8/16/32-bit, `sbreadonaddr`, `sbreadondata`, `sbautoincrement`, while running or halted. A write to RAM also writes the instruction memory (loading programs, software breakpoints) |
| Triggers | 2 × `mcontrol` (type 2): execute (exact pc) and load/store address match, `action` = enter debug mode, `timing` = before. So GDB has 2 hardware breakpoints/watchpoints |
| Not supported | program buffer, abstract memory access, `hartreset`, `resethaltreq`, `abstractauto`, quick access, authentication, `dcsr.stopcount/stoptime` (counters and timer keep running while halted), trigger chaining, value matching, M-mode access to the trigger CSRs (only the debugger reaches `tselect`/`tdata*`/`tinfo`; an instruction naming one traps as illegal, which the spec allows only when no triggers exist) |

OpenOCD 0.12 prints a warning that it can't run `fence.i` without a program buffer. Nothing
needs it here: the core has no instruction cache, and the debugger's writes go straight into
the instruction memory.

## How the core does it

**Halting** works like an interrupt, at the same commit point (EX, docs/interrupts.md), but
without the trap: when a halt is due, the instruction in EX is killed (it will run again after
the resume), its pc goes to `dpc`, and the core enters debug mode. In debug mode EX lets
nothing through (ID/EX is flushed every cycle and nothing in EX writes a register, memory or
a CSR), while the older instructions in MEM and WB finish normally. When they are gone the
core reports `halted`. A halt beats an interrupt or exception in the same cycle; between
debug causes the order is trigger, ebreak, haltreq, step. The halt decision is made from
flops a cycle ahead (like `irq_pending`), so it adds no logic to the branch-redirect path.

**Resuming** is a redirect to `dpc`, through the same mux as an `mret` (`trap_vector` is
`dpc` while in debug mode). With `dcsr.step` set, the first instruction to leave EX (or the
first trap) arms the step, and the next instruction to reach EX halts with cause 4. Interrupts
are masked while `dcsr.step` is set.

**Register access** only while halted: a GPR read uses the register file's rs2 read port (ID
is idle), a GPR write goes into the MEM/WB register (MEM is empty), and the WB stage writes it
like any result. CSRs have their own debug read mux and share the write decode with the
`csrrw` family. Writing a read-only CSR or a missing one fails with `cmderr` 3, as the spec
says. The "no such CSR" answer comes from a flop, a cycle after the address (its decode in front
of every CSR's write enable was one of the board builds' longest paths), so an access is granted
the cycle after the request shows up: two cycles per register access instead of one. The answer
(ack, error, read data) then goes back to the debug module from flops a cycle later still
(JFPU-CNN-SOC guide 64): the register file's read carries WB's data through its write-first
bypass, and in the board builds a peripheral RAM read ran through it into `data0`. Three cycles.

**Hardware triggers** are compared in ID, a cycle early: an execute trigger compares the
pc in ID, and a load/store trigger precomputes `tdata2 - imm` there, so EX only compares
`rs1` (after forwarding) to that. The subtraction starts from the instruction bits, not from
`imm_gen`: both candidate immediates (I-type for loads, S-type for stores; an amo's is 0) are
subtracted in parallel and the opcode picks one, which keeps the decode out of the adder's way.
The `rs1` compare used to reach the halt in the same cycle, and through it every commit enable.
Since guide 64 a load or store waits one cycle in EX while any load/store trigger is set
(`lc_hold`): that cycle registers the compare, and the next halts or commits from the flop. So a
watchpoint costs one cycle per load or store while it is set, and nothing once GDB removes it. A load/store trigger fires before the access (the
instruction does not run); GDB knows this from `timing = 0` and steps over it.

**System bus access** shares the core's data port: `rv32i_core` puts the debugger's access on
the bus in a cycle when MEM isn't using it, and acks it when it completes, so it works with a
running core and with Wishbone wait states. Only register access (abstract commands) needs the
core halted; one sent while it runs fails with `cmderr` 4.

**The JTAG transport** (`rv32i_dtm`) is sampled in the clk domain through two-flop
synchronizers instead of running on TCK, so there is no second clock, no clock crossing and no
extra timing constraint. The cost is the speed limit: TCK at most clk/8 (clk/16 on a board, for
TDO's sake, see above).

## Ports

| Port | |
|---|---|
| `dbg_rst_n` | reset for the debug logic only. Use the board's power-on reset, not `rst_n` combined with `ndmreset_o` |
| `jtag_tck`, `jtag_tms`, `jtag_tdi`, `jtag_tdo` | the JTAG pins (asynchronous inputs). Tie to 0 when unused |
| `ndmreset_o` | the debugger asks to reset the system: OR it into the core's (and the rest of the system's) reset |

IDCODE is `JTAG_IDCODE` (default `0x1DEB0001`; OpenOCD's `-expected-id`).

## Verification

- `make debug-test`: the GDB session above, in all four memory configs (`MEM_CFG`)
- `make -C dv dbg-regress`: `DebugTest`, random programs with random interrupts and bus wait
  states while a JTAG debugger (`dv/tb/jtag.py`) keeps halting them at random moments,
  checking `dcsr.cause`, reading GPRs against the register file, writing and restoring GPRs and
  memory, reading CSRs, checking error codes, and single-stepping (each step must retire exactly
  one instruction or take one trap), including steps onto a load or store that a trigger
  watches (the halt must report the trigger, which outranks the step). The ISS scoreboard checks every program as in
  `RandomTest`: halting must not change what the program does
- `formal/isa.sby` `dbg_*` tasks: the pipeline checks (`pc`, `reg`, `mem`, with and without bus
  stalls) with a debugger that may halt and resume at any cycle. They prove that a halt never
  loses, repeats or corrupts an instruction, and that a killed load or store never reaches
  the bus. `dbg_trap_*` add free interrupts and illegal instructions: traps (mcause, mepc,
  mtval, the vector) stay right when halts land among them. `coverdbg` shows a halt, a resume
  and a halt that kills a store are reachable, `coverdbgtrap` a halt that beats a pending
  interrupt and one that kills an instruction that would have trapped
