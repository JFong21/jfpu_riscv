# Changelog

Versions are tags in this repo. A consumer pins one. Ports or parameters changing
means a minor bump while this is still 0.x.

## Unreleased

- more margin on the commit paths for the 100 MHz board builds (JFPU-CNN-SOC guide 68). After
  guide 64 the DDR2 detector's failing paths (all 20) were `ex_mem RegWrite` -> forward select
  -> `op_a` -> jalr target adder -> misaligned-target check -> `trap` -> `retire` -> the
  `minstret` enables. Zero cycles, nothing software can see changes:
  - **`minstret` counts a cycle late** (`rv32i_csr`): `retire` (and `retire2`) only load
    `ret_q`/`ret2_q`, and `minstret` adds them the next cycle. Reads (CSR instructions and the
    debugger) see `minstret_a` = `minstret` + the pending count, a mux selected by the flop
    between two increments made from the flop, so every read gives exactly what the old
    counter gave. A write still replaces the writer's own count; the half not written keeps
    the pending count. Formal `instret_eq` checks `minstret_a` against the old counter every
    cycle.
  - **misaligned-jump check from the low bits** (`rv32i_datapath`): jal's bit 1 is
    `pc[1] ^ imm[1]`, worked out in ID (`jmj_q`); jalr's is `rs1[1] ^ imm[1] ^ (rs1[0] & imm[0])`,
    one LUT from `op_a[1:0]` (`jmr_q`), instead of the target adder's carry chain. Formal
    `jmp_flag` checks it against the adder's bit 1.
  - **RegWrite folded into the forwarding flags**: `fm1_q`/`fm2_q` take EX/MEM's next RegWrite
    (`ex_mem_d.RegWrite`), `fw1_q`/`fw2_q` MEM/WB's next (EX/MEM's), so `fwd_a`/`fwd_b` are
    flops and `op_a`/`op_b` are one LUT from their sources. Still checked against
    `fwd_a_ref`/`fwd_b_ref` (formal `fwd_flags`, dv, `tb_sys`).
  - **the ALU's inputs have their own selects** (`am1_q`/`am2_q`/`aw1_q`/`aw2_q`) with the
    ALUSrc muxes folded in: a forward is only selected when the ALU takes the register, and the
    third source (`pc`/`imm` or the register) is picked from flops. `alu_op_a`/`alu_op_b` are one
    LUT from their sources and the `op_a`/`op_b` selects lose half their fanout (the drone build
    missed by 0.38 ns on `fm1_q` (fanout 66) -> `op_a` -> `alu_op_a` -> adder -> `ex_result`).
    Formal `alu_ops` (and the dv testbench, `tb_sys`) check them against the old form.
  New mutants `mis_jalr_carry`, `instret_pend_lost`, `instret_own_counted`, `fwd_mem_we_stale`, `alu_fwd_srca`;
  `mis_jump_unchecked` and `fwd_rs_from_id` follow the new text.

- shorter commit paths for the 100 MHz board builds (JFPU-CNN-SOC guide 64). Vivado's failing
  paths in the language-model, DDR2 detector, keyword-spotter and graphics boards all ran
  `ex_mem RegWrite` -> forward select -> operands -> branch compare (or a debug load/store
  trigger compare) -> `trap` -> `retire` -> the `minstret`, `mepc`/`mcause`/`mtval` and NNU
  accumulator enables, or forward select -> ALU -> `ex_result`. `rv32i_datapath`:
  - **late checks** (`lc_hold`, part of `ex_busy`): a branch whose target has bit 1 set
    (`pc[1] ^ imm[1]`, known from flops) and, while the debugger has a load/store trigger set, a
    load or store, wait one cycle in EX. That cycle registers the branch compare (`lc_br_q`) and
    the trigger compares (`lc_dt_q`); the next commits from the flops. Operands are refreshed
    meanwhile the load-use way (`upd1`/`upd2`). Whether an instruction needs it (`lcn_q`) is
    worked out in ID and loaded with ID/EX like `xm_q`, so the hold is one LUT from flops
    (`lcn_ref`, the direct form, is checked equal in formal `lcn_flag`, dv and `tb_sys`). Cost: one cycle for such a branch (no compiler
    emits one: `rv32mi/rv32si-p-ma_fetch` +2 cycles, every other riscv-test unchanged) and one
    per load/store only while a data trigger is armed.
  - **forwarding selects from flops**: the register-number compares (EX's rs1/rs2 against
    MEM's and WB's rd, rd != 0) are made a cycle ahead on what the pipeline registers are about
    to take (`fm1_q`/`fm2_q`/`fw1_q`/`fw2_q`); only the RegWrite bits are left in the cycle.
    The bus freeze (`mem_stall`) only reaches their enables. A debugger's register write is
    left out (it happens only while halted), so they equal the direct compare whenever EX is
    valid, which is what the checkers check.
    `fwd_a_ref`/`fwd_b_ref` (the old `rv32i_forwarding_unit`) are checked equal every cycle by
    formal (`fwd_flags`), the dv testbench and `tb_sys`. Zero cycles.
  - the debugger's abstract register answer (ack, err, read data) comes from flops, a cycle
    after the access (`dbg_ack_q`, `dbg_err_q`, `dbg_rdata_q`): `rd2`'s write-first bypass
    carried a peripheral RAM read into the debug module. Abstract register accesses take one
    cycle more.
  New mutants `lc_no_refresh`, `lc_no_hold`, `fwd_rs_from_id`, `fwd_rd_in_stall`; three mutants'
  text updated (`ld_held_load`, `mis_branch_not_taken`, `bp_replay_loads`).

- shorter debug paths for the 100 MHz board builds (JFPU-CNN-SOC guide 58), cycle counts of
  programs unchanged, `DEBUG = 0` proven unchanged (`formal/equiv.sh`: default, sync memories,
  MMU + caches). `rv32i_datapath`: a load/store trigger's `tdata2 - imm` is subtracted from the
  instruction's I- and S-type immediate bits in parallel and picked by opcode, instead of after
  the control unit and `imm_gen` (the longest path in the DEBUG builds, ~11.4 ns estimated);
  an abstract register access is granted the cycle after its request shows (`dbg_seen_q`).
  `rv32i_csr`: `dbg_csr_err` is now a flop (one cycle after the address), off the CSR write
  enables. Abstract register accesses take one cycle more.

- out-of-order formal check (formal/README.md, "The out-of-order core"): new `formal/ooo.sby`
  and `formal/rv32i_ooo_formal.sv` (k-induction of internal invariants + bounded ISA checks on a
  small configuration), nine `ooo_` mutants in `formal/mutate.py`. `RV32I_ALU_ALTOPS` define
  (formal only) in `rv32i_alu`. **Fix** in `rv32i_ooo`: a checkpoint's saved load/store queue tail
  could fall more than 2 x LQ_N behind the head while its branch waited (wrong-path loads coming
  and going), and a mispredict on that branch then lost a committed store; the saved tail now
  moves with the head (`tests/asm/ooo_ckwrap.S`). `OOO = 0` unchanged (`formal/equiv.sh`).
  `rv32i_datapath` no longer drives `w_slot` twice in builds without the MMU (Vivado warning;
  the value was unused there, equivalence-checked unchanged).

- out of order (docs/out_of_order.md): **new parameters `OOO`** (default 0: the core as before,
  and the dual-issue core as before, both proven by `formal/equiv.sh`) **and `IOMEM_LO` /
  `IOMEM_HI`** (IO whose reads have no side effects, default empty). `OOO = 1` builds
  `rv32i_ooo`: 2-wide fetch/rename/commit, 16-entry reorder buffer (values in the ROB), 8-entry
  issue queue with wake-up two cycles ahead (dependent ALU ops back to back), two ALUs and the M
  unit, 8-entry load/store queue (stores after commit, loads past stores with known addresses),
  4 rename checkpoints, a return stack, precise traps. `$fatal` for `OOO = 1` with `ISSUE = 2`,
  `IMEM_SYNC = 0`, `DEBUG`, caches, MMU, A, F, V or `HARTS > 1`. `make -C dv ooo-regress`;
  `tb_firmware` takes `+slow` (sets the `CYCLE_CHECK` flag). `tests/asm/irq.S` subtests 23-25
  read their stores back before checking (a store may still be on its way after it retires).
  CoreMark 1.34x fewer cycles than `OOO = 0`, ~13.5 ns raw estimate (dual issue ~13.4), ~28k LUTs.
  Review fixes: a memory-like IO load killed during a bus wait no longer reaches the CDB with a
  reused tag, `io_pend` only for an IO load that entered M; `make -C dv IOMEM=1` (in
  `ooo-regress`) and a simulation check on CDB tags

- vector unit timing (docs/vector.md "Size and timing"): `V_EXT = 1` core ~23 -> ~13.5 ns
  estimated (Yosys 0.60), 21.7k LUTs, 26 DSPs. Costs one cycle per load/store and reduction, one
  at the start of an indexed access and one per divide element (`tests/vec/vcycles.sh`).
  **Fix**: a segment load that wrote field 0 of element `vstart` and faulted on field 1 left VS
  Clean; `rv32i_vec` has a new output `wrote` and `rv32i_csr` a new input `v_wrote` (VS Dirty if
  `vstart` moved or the unit wrote). New `formal/vls.sby` (15 load/store shapes + cover) and six
  `vls_` mutants. `V_EXT = 0` unchanged (`formal/equiv.sh`).

- dual issue (docs/dual_issue.md): **new parameter `ISSUE`** (default 1: the core as before,
  proven by `formal/equiv.sh`, which now maps the datapath's `g_single` generate name). `ISSUE = 2`
  builds `rv32i_dual`: two lanes, in order, a fetch queue (`QDEPTH`), pairing rules, precise traps
  with two lanes, minstret +2 (`rv32i_csr` input `retire2`). New blocks `rv32i_regfile2`; new
  `PORTS` on `rv32i_btb`, second read port on the instruction memory. `$fatal` for `ISSUE = 2` with
  `IMEM_SYNC = 0`, `DEBUG`, caches, MMU, A, F or `HARTS > 1`. New `formal/dual.sby` (21 tasks,
  `run_all.sh N dual`), `make -C dv dual-regress`. CoreMark 1.23x fewer cycles at a slower clock

- fix, several harts (docs/smp.md): a translated amo or sc that missed in the data TLB after
  taking the bus lock came back from the walker and waited for the lock it already held, forever,
  keeping it from the other hart too (two-hart xv6 froze before its shell). It now goes on.
  `HARTS = 1` was never affected. New `make sys-coh-test` (sys-test on a `HARTS=2` core, the lock
  granted by `tb_sys`) and mutant `lk_rewait_after_walk` in `tests/sys/mutate.py`; `tb_sys`
  prints `gp` (the subtest) when a test gives no result. New `formal/lock.sby`: BMC of one
  hart's lock FSM (with the MMU, traps, interrupts, debug halts) against a bounded environment;
  the lock is never held 40 cycles in a row, nor while halted, and is kept from the check to the
  store's write. Fails on the old rule; 4 `lock_*` mutants in `formal/mutate.py`

- single-precision floating point (docs/f_extension.md): **new parameter `F_EXT`** (default 0:
  the core as before, proven by `formal/equiv.sh`). New block `rv32i_fpu` (every F instruction,
  IEEE 754 with all rounding modes, flags, subnormals and fused multiply-add; multi-cycle in
  EX), 32 f registers, `fflags`/`frm`/`fcsr`, `mstatus.FS`/`SD`, `misa` F bit, f0-f31 through
  the debugger (regno 0x1020-0x103f). `sw/crt0.S` turns FS on for firmware built with F. Tests:
  `tb_rv32i_fpu` against Berkeley SoftFloat + TestFloat (`tools/softfloat.sh`), `make sys-ftest`
  (riscv-tests `rv32uf` p and v), `tests/asm/fpu.S`, `make debug-ftest`. Formal: `fpu.sby`
  (the unit against an independent spec), `isa.sby` `f_*` tasks (the FS Off and reserved-`frm` traps in the trap spec too), 10 `f_*` mutants. Not checked
  in Vivado; the F build's timing estimate is ~13.4 ns against ~9.1 without it

- several harts (docs/smp.md): **new parameters `HARTS`, `HART_ID`** (default 1 / 0: the core as
  before, proven by `formal/equiv.sh`) and **new ports** `irq_timer_i`, `irq_soft_i`, `mtime_i`,
  `lk_req_o`, `lk_gnt_i`, `snp_valid_i`, `snp_line_i` (tie the inputs to 0 with `HARTS = 1`). New
  blocks `rv32i_coh` (coherent interconnect: round-robin, in-order reads, snoop broadcast, bus
  lock) and `rv32i_clint` (multi-hart CLINT). Data and instruction caches take snoops (`SNOOP`)
  with a fill kill; amo/sc hold the bus lock; `fence` and `lr` wait for the write buffer;
  snoops clear the reservation; `mhartid` reads `HART_ID`. `formal/coh.sby` proves the data
  caches coherent (k-induction) and `mutate.py` gains 9 `coh_*` mutants. `formal/equiv.sh` ties
  off ports the older commit lacks. Not checked in Vivado

- supervisor mode, Sv32 virtual memory and the A extension (docs/mmu.md): **new parameters
  `MMU`, `A_EXT`** (default 0: the core as before) and `ITLB_ENTRIES`/`DTLB_ENTRIES` (8). S and
  U modes, `medeleg`/`mideleg`, the S CSRs, `satp`, `sret`, `sfence.vma`, mstatus
  SUM/MXR/MPRV/TVM/TW/TSR, `mcounteren`/`scounteren`, PMP CSRs that read 0. `rv32i_mmu`:
  fully associative ITLB/DTLB with megapages, Svade A/D faults, a walker reading PTEs through
  the data cache. The instruction cache is tagged with physical addresses (new `ptag_en`/`ptag`
  inputs). Translated loads/stores and all atomics take a multi-cycle path in EX. `MMU=1` needs
  both caches. `make sys-test`: riscv-tests `p` and `v` environments (140 pass) and
  `tests/sys/mmu.S` (31 subtests; `tests/sys/mutate.py` checks that 28 injected RTL bugs
  each fail it). Formal `mutate.py` patterns follow the moved lines (and `no_ifid_flush`,
  stale since the caches). Not checked in Vivado

- neural-network instructions (docs/nn_extension.md): **new parameter `NN_EXT`** (default 1).
  `nn.mac`, `nn.acc`, `nn.rq` in custom-0 (`0001011`), carried out by the new `rv32i_nnu` in
  EX with four 32-bit accumulators inside it: 4x int8 dot product + accumulate at one per
  cycle, read/set, and requantize to int8 (the CNN accelerator's `requant`). Reads wait in EX
  like an M instruction. `misa` reads `0x4080_1100` (X bit). Every other custom-0 encoding is
  illegal. `make test` also runs `nn.S` and `csr.S` on an `NN_EXT=0` core. Open-source size
  estimate +6 DSP48, ~+780 LUTs; worst post-synth path unchanged. Not checked in Vivado
- a core with only one of `ICACHE_SETS`/`DCACHE_SETS` above 0 now stops with `$fatal`: the
  other side's accesses to the cached region silently went to the on-chip memory
- JTAG debug (docs/debug.md): **new parameter `DEBUG`** (default 0, nothing built) and
  **new ports** `dbg_rst_n`, `jtag_tck`, `jtag_tms`, `jtag_tdi`, `jtag_tdo`, `ndmreset_o`. With
  `DEBUG=1`, `rv32i_dtm` (JTAG TAP, sampled with clk, TCK at most clk/8) and `rv32i_dm` (RISC-V
  External Debug 0.13.2 debug module: halt, resume, step, ndmreset, abstract register access to
  GPRs and CSRs, system bus access) let stock OpenOCD 0.12 and GDB debug the core. Halting is
  taken in EX like an interrupt but without the trap; `dcsr`, `dpc`, 2 `mcontrol` triggers
  (execute, load/store address), `ebreak` into debug mode. The instruction memory gets a write
  port (debugger writes to RAM land in both). `make debug-test` (OpenOCD + GDB against the
  simulation, 24 checks), `make -C dv dbg-regress` (random halts against the ISS), formal
  `dbg_*` tasks. Timing with `DEBUG=1`: see the PR
- timing: a load's consumer now waits in EX instead of ID (`rv32i_hazard_unit` checks ID/EX
  against the load in MEM, or in WB with `DMEM_SYNC=1`, all flops). With `IMEM_SYNC=1` the
  instruction memory's read no longer reaches the PC and pipeline enables: BRAM -> decode ->
  register compare -> `pc_en` was the core's longest path. Same bubbles, same cycle count on
  every firmware test. While it waits, ID/EX takes WB's writes to its source registers
  (operand refresh). The source register numbers in ID skip the valid gate. No port or
  parameter changes. Open-source estimate only (JFPU-CNN-SOC study/timing), not Vivado
- the M extension (docs/m_extension.md): `rv32i_mdu` in EX, `mul`/`mulh`/`mulhsu`/`mulhu` in
  4 extra cycles, `div`/`divu`/`rem`/`remu` in 35, divide by zero and overflow as the spec
  says (no trap). **New parameter `M_EXT`** (default 1); `misa` reads `0x4000_1100`. An M
  instruction waits in EX with IF/ID held while MEM and WB drain; an interrupt waits for it
  to finish and is then taken on it. `make test` also runs the firmware on an `M_EXT=0`
  core. Firmware builds with `-march=rv32im_zicsr`. 100 MHz
  timing not checked in Vivado yet
- misaligned exceptions (docs/interrupts.md): `lh`/`lhu`/`sh` at an odd address and `lw`/`sw`
  at one that isn't a multiple of 4 trap (mcause 4/6, mtval = the address) instead of dropping
  the low address bits; `jal`, `jalr` and taken branches to a target with bit 1 set trap
  (mcause 0, mtval = the target). Firmware that relied on the old behaviour now traps
- Wishbone wait states: `wb_stall_i` is honoured and an ack may come any number of cycles
  late; the whole pipeline freezes meanwhile. An ack on the next cycle still costs nothing.
  A missing ack now hangs the core instead of reading 0. 100 MHz timing not re-checked yet
- machine-mode traps and interrupts (docs/interrupts.md): Zicsr, the M-mode CSRs and the
  Zicntr counters (`rv32i_csr`), illegal-instruction/`ecall`/`ebreak` exceptions, `mret`,
  software/timer/external interrupts with direct or vectored `mtvec`, and a CLINT-style
  timer inside the core (`rv32i_timer`, `TIMER_EN`/`TIMER_BASE`/`TIMER_DIV`). **New port
  `irq_ext_i`** (tie to 0 if unused). An illegal word, all-zero included, now traps instead of
  running as a nop. Taken in EX, so it costs no stall; the trap request is all flops and stays
  off the branch-redirect path
- closes 100 MHz post-route on the Artix-7 100T (see the PR for the per-config numbers).
  The IF/ID and ID/EX flushes only clear the control bits, so `redirect_taken`
  stays off the payload flops. With `DMEM_SYNC=1` a load's data is no longer
  forwarded from WB: its consumer stalls in ID until the register file's write-first
  bypass can supply it. That's one extra bubble for a consumer one or two behind a load
  (+1% cycles on the firmware suite, +3% on load-heavy random code)
- `scripts/ooc_impl.tcl` places and routes an OOC checkpoint, and `IMPL=1 scripts/ooc_sweep.sh`
  runs it for all four configs
- `dv/`: cocotb + pyuvm testbench with an ISS scoreboard and constrained-random programs
- `formal/`: SymbiYosys ISA checks in the style of riscv-formal (insn, reg, pc, liveness,
  no wrong-path stores) for all four memory configs, and `formal/mutate.py`, which injects
  six pipeline bugs and checks each is caught. No RTL change
- the in-repo Nexys A7 demo is gone. board designs are separate projects that add
  this repo as a submodule, which is what `docs/integration.md` describes - keeping
  a second copy of gpio/xdc here only made the two drift

## v0.1.0

- every module and the package are `rv32i_` prefixed now, and `cpu_top` is
  `rv32i_core`. the opcode/ALU/immediate `` `define ``s became `rv32i_pkg`
  constants, so the core exports no global macros
- `rv32i_core` gained a Wishbone B4 pipelined master for MMIO, with
  `IO_BASE`/`IO_MASK` deciding what goes out to it (`rv32i_dbus.sv`)
- `IMEM_SYNC`/`DMEM_SYNC` pick LUTRAM or block RAM per memory, same cycle timing
  either way. `IMEM_WORDS`/`DMEM_WORDS` set the depths
- data memory takes `DMEM_HEXFILE`, so `.rodata`/`.data` survive on hardware
- branches resolve with their own comparator instead of the ALU flags, which was
  the critical path
- `rv32i_core` has no board I/O at all now. board designs are separate projects that
  add this repo as a submodule
- `rv32i_core.f` / `rv32i_core.tcl` for consumers, checked by `make test`
- `sw/` holds a portable crt0 and linker script, so firmware for a real design no
  longer has to borrow the test harness in `tests/env`
