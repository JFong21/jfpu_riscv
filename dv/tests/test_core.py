"""pyuvm tests for rv32i_core: every check compares the core against the ISS, event by event.

    FirmwareTest  the repo's asm and C suite (tests/build/*.bin), now scoreboarded per instruction
    RandomTest    constrained-random programs from rvgen, RAND_COUNT of them from RAND_SEED
    ResetTest     resets a running program at chosen moments (Wishbone cycle open, stall,
                  redirect, bus wait), checks the core goes quiet and comes back clean, then runs a
                  fresh program to completion against the ISS
    DebugTest     (DEBUG=1 build) random programs again, with a JTAG debugger (tb/jtag.py) that
                  keeps halting them, single-stepping, and reading and writing registers, CSRs
                  and memory, while interrupts and bus waits go on. Halting must be invisible:
                  the ISS comparison is the same as RandomTest's

Every program runs against a Wishbone slave with its own wait-state profile (env.waits):
a third with none, the rest with stall_i and late acks at random.

Both write functional coverage to dv/build/coverage_<test>_<cfg>.json.
"""

import glob
import json
import os
import sys
import random
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tb"))

import cocotb
import pyuvm
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Timer
from pyuvm import uvm_test, ConfigDB

from env import RV32IEnv, Coverage, waits
from rvgen import build_image
from jtag import Debugger, DebugError, DCSR, DPC

REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def irq_rate(seed):
    """How often the testbench raises the external interrupt, per cycle, for one program:
    a third get none, the rest a light or a heavy storm."""
    r = random.Random(seed * 7919).choice([0.0, 0.0, 0.002, 0.01, 0.03, 0.05])
    # a chance per cycle. With the cached configs' tiny caches and slow memory an instruction can
    # cost 50+ cycles, so the handler alone outlasts the gap between interrupts and the program
    # never gets past it (a livelock of the test, rand_1 in 4x2 lines write-through): a tenth
    return r / 10 if (os.environ.get("CACHE") or "0") == "1" else r
WORDS = 1024
CACHED = (os.environ.get("CACHE") or "0") == "1"
DUAL = (os.environ.get("ISSUE") or "1") == "2"
OOO = (os.environ.get("OOO") or "0") == "1"
# firmware checks on exact cycle counts (mcycle deltas, a timer due in N ticks, the multiplier's
# latency) don't hold when a cache miss can land between two instructions. In the cached configs
# every program gets a non-zero word at SLOW_FLAG (tests/env/test.h), and those checks
# (CYCLE_CHECK) skip themselves; everything else in the test still runs and must pass
SLOW_FLAG = 0xFF4


def flag_slow(image):
    """The program image as the core's memories and the ISS alike start with it."""
    # (and on the out-of-order core, where a CSR write refetches what follows it)
    if not CACHED and not OOO:
        return image
    return image.ljust(SLOW_FLAG, b"\0")[:SLOW_FLAG] + (1).to_bytes(4, "little") + image[SLOW_FLAG + 4:]
# the cached configs' tiny caches with slow memory run some programs at an IPC of ~0.1
TIMEOUT = int((os.environ.get("TIMEOUT_CYCLES") or ("2000000" if os.environ.get("CACHE") == "1" else "200000")))


class BaseTest(uvm_test):
    def build_phase(self):
        ConfigDB().set(None, "*", "DUT", cocotb.top)
        self.env = RV32IEnv("env", self)
        self.failures = []
        self.cfg = f"i{(os.environ.get('IMEM_SYNC') or '0')}d{(os.environ.get('DMEM_SYNC') or '0')}" \
                   + (os.environ.get("CACHE_CFG") or "") + ("_dual" if DUAL else "") + ("_ooo" if OOO else "") \
                   + ("_iom" if (os.environ.get("IOMEM") or "0") == "1" else "")
        self.cov = Coverage(self.cfg)
        self.ran = 0

    def connect_phase(self):
        self.env.mon.cov = self.cov
        self.env.slave.cov = self.cov

    def load(self, image):
        d = cocotb.top
        words = [int.from_bytes(image[i:i + 4].ljust(4, b"\0"), "little")
                 for i in range(0, min(len(image), WORDS * 4), 4)]
        words += [0] * (WORDS - len(words))
        imem = d.u_core.u_instr_mem.u_base_mem.mem
        dmem = d.u_core.dm.u_base_mem.mem
        for i, w in enumerate(words):
            imem[i].value = w
            dmem[i].value = w
        if CACHED:                          # the memory behind the caches (tb/cache_mem.sv)
            cmem = d.u_cmem.mem
            for i, w in enumerate(words):
                cmem[i].value = w

    def reset_errors(self):
        """What has to be true of the core while rst_n is low."""
        d, u = cocotb.top, cocotb.top.u_core
        why = []
        if int(d.wb_cyc_o.value) or int(d.wb_stb_o.value):
            why.append("Wishbone cyc/stb high during reset")
        if int(u.dm.u_base_mem.byte_we.value):
            why.append("data RAM written during reset")
        v = int(d.tr_valid.value)
        for i, stage in enumerate(("IF/ID", "ID/EX", "EX/MEM", "MEM/WB")):
            if v >> i & 1:
                why.append(f"{stage} valid during reset")
        if int(cocotb.top.tb_pc.value):
            why.append(f"pc {int(cocotb.top.tb_pc.value):#x} during reset")
        return why

    async def reset_core(self, image, phase_ns=0, irq_rate=0.0, seed=0, wait=None):
        d = cocotb.top
        if phase_ns:
            await Timer(phase_ns, units="ns")    # the reset is asynchronous: land it mid-cycle
        d.rst_n.value = 0
        self.env.mon.active = False
        await FallingEdge(d.clk)
        self.load(image)
        self.env.slave.reset(irq_rate, seed, wait or waits(seed))
        # the cached memory's latency: none, light or heavy, per program
        d.cm_wait.value = random.Random(seed * 104729 + 7).choice([0, 1, 1, 2, 2]) if CACHED else 0
        self.env.mon.restart()
        bad = []
        for _ in range(3):
            bad += self.reset_errors()
            await FallingEdge(d.clk)
        bad += self.reset_errors()
        rf = d.tb_rf
        dirty = [r for r in range(1, 32) if int(rf[r].value)]
        if dirty:
            bad.append(f"registers not cleared by reset: {['x%d' % r for r in dirty[:6]]}")
        elif self.cov:
            self.cov.hit("reset:rf_cleared")
        return sorted(set(bad))

    async def run_program(self, name, image, phase_ns=0, irq_rate=0.0, seed=0):
        d = cocotb.top
        image = flag_slow(image)
        env = self.env
        env.sb.start(image, self.cov)
        bad = await self.reset_core(image, phase_ns, irq_rate, seed)
        env.sb.errors += [f"reset: {b}" for b in bad]
        d.rst_n.value = 1
        env.mon.active = True
        start = env.mon.cycle
        while env.sb.tohost is None and env.mon.cycle - start < TIMEOUT:
            await ClockCycles(d.clk, 16)
        await ClockCycles(d.clk, 8)          # let older register writes drain out of WB
        env.mon.active = False
        self.check_program(name, env.mon.cycle - start)

    def check_program(self, name, cycles):
        sb, d = self.env.sb, cocotb.top
        why = list(sb.errors)
        if sb.tohost is None:
            why.append(f"timed out after {cycles} cycles, no tohost write")
            why.append(f"at the end: pc {int(d.tb_pc.value):#x}, EX {int(d.tr_irq_pc.value):#x}, "
                       f"valid (WB MEM EX ID) {int(d.tr_valid.value):04b}, "
                       f"mem_stall {int(d.tr_stall.value)}, {sb.iss.retired} retired, {sb.n_irq} interrupts")
        elif sb.tohost != 1 and not why:
            why.append(f"program reported failure, tohost={sb.tohost:#x} "
                       f"(subtest {sb.tohost >> 1})")
        leftover = [str(e) for q in sb.exp.values() for e, _, _ in q]
        if leftover and not why:
            why.append(f"ISS events the core never produced: {leftover[:4]}")
        if not why:
            rf = d.tb_rf
            for r in range(1, 32):
                got = int(rf[r].value)
                if got != sb.iss.x[r]:
                    why.append(f"final x{r} = {got:#010x}, ISS has {sb.iss.x[r]:#010x}")
        why += [f"wishbone: {v}" for v in self.env.slave.violations]
        self.ran += 1
        if why:
            self.logger.error(f"FAIL {name}: " + "; ".join(why[:6]))
            self.failures.append(name)
        else:
            self.logger.info(f"pass {name}: {sb.matched} events matched, "
                             f"{sb.iss.instret} instructions, {sb.n_irq} interrupts, "
                             f"{cycles} cycles")

    async def run_all(self):
        raise NotImplementedError

    async def run_phase(self):
        self.raise_objection()
        cocotb.start_soon(Clock(cocotb.top.clk, 10, units="ns").start())
        await self.run_all()
        self.drop_objection()

    def report_phase(self):
        rep = self.cov.report()
        os.makedirs(os.path.join(HERE, "..", "build"), exist_ok=True)
        out = os.path.join(HERE, "..", "build", f"coverage_{self.tag}_{self.cfg}.json")
        with open(out, "w") as f:
            json.dump(rep, f, indent=1)
        self.logger.info(f"coverage {rep['hit']}/{rep['total']} bins ({rep['percent']}%), "
                         f"{len(rep['holes'])} holes: {rep['holes'][:40] or 'none'}")
        for e in rep["illegal"]:
            self.logger.error(f"illegal coverage bin hit: {e}")
        self.logger.info(f"{self.ran - len(self.failures)}/{self.ran} programs passed")

    def check_phase(self):
        assert self.ran > 0, "no programs ran"
        assert not self.failures, f"{len(self.failures)} failed: {self.failures[:10]}"
        assert not self.cov.illegal, f"illegal bins hit: {self.cov.illegal}"


@pyuvm.test()
class FirmwareTest(BaseTest):
    tag = "firmware"

    async def run_all(self):
        bins = sorted(glob.glob(os.path.join(REPO, "tests", "build", "*.bin")))
        only = os.environ.get("TEST")
        if only:
            bins = [b for b in bins if os.path.basename(b)[:-4] == only]
        for b in bins:
            name = os.path.basename(b)[:-4]
            with open(b, "rb") as f:
                # each program gets its own (fixed) wait-state profile
                await self.run_program(name, f.read(), seed=zlib.crc32(name.encode()))


@pyuvm.test()
class RandomTest(BaseTest):
    tag = "random"

    async def run_all(self):
        count = int((os.environ.get("RAND_COUNT") or "50"))
        base = int((os.environ.get("RAND_SEED") or "1"))
        length = int((os.environ.get("RAND_LEN") or "400"))
        work = os.path.join(HERE, "..", "build", "rand")
        os.makedirs(work, exist_ok=True)
        for seed in range(base, base + count):
            await self.run_program(f"rand_{seed}", build_image(seed, length, work),
                                   irq_rate=irq_rate(seed), seed=seed)


@pyuvm.test()
class ResetTest(BaseTest):
    tag = "reset"
    # during_wb_req: the stb cycle. during_wb_ack: the cycle after it, when cyc is held
    # only by the dbus's io_out flop waiting on the ack
    # during_bus_wait: the pipeline frozen by a stall_i or a late ack
    TARGETS = ["mid_program", "during_wb_req", "during_wb_ack", "during_stall", "during_redirect",
               "during_bus_wait"]

    def condition(self, tgt):
        u = cocotb.top.u_core
        if tgt == "during_wb_req":
            return int(cocotb.top.wb_stb_o.value) == 1
        if tgt == "during_wb_ack":
            return int(cocotb.top.wb_cyc_o.value) == 1 and int(cocotb.top.wb_stb_o.value) == 0
        if tgt == "during_stall":
            return int(cocotb.top.tb_load_use.value) == 1
        if tgt == "during_redirect":
            return int(cocotb.top.tb_redirect.value) == 1
        if tgt == "during_bus_wait":
            return int(u.mem_stall.value) == 1
        return True

    async def run_all(self):
        d = cocotb.top
        reps = int((os.environ.get("RESET_COUNT") or "4"))
        base = int((os.environ.get("RAND_SEED") or "1")) + 100000
        work = os.path.join(HERE, "..", "build", "rand")
        os.makedirs(work, exist_ok=True)
        rng = random.Random(base)
        k = 0
        for rep in range(reps):
            for tgt in self.TARGETS:
                k += 1
                # program A runs unchecked until the reset lands in it
                a = build_image(base + 2 * k, 400, work)
                self.env.sb.iss = None
                await self.reset_core(a, wait="heavy")
                d.rst_n.value = 1
                await ClockCycles(d.clk, rng.randint(5, 300))
                await FallingEdge(d.clk)
                for _ in range(5000):
                    if self.condition(tgt):
                        break
                    await FallingEdge(d.clk)
                else:
                    self.logger.warning(f"reset target {tgt} never came up in program A")
                    continue
                # every condition true right now counts, the target is just what we waited for
                self.cov.hit("reset:mid_program")
                for t in self.TARGETS[1:]:
                    if self.condition(t):
                        self.cov.hit(f"reset:{t}")
                # program B starts from this reset and has to run clean
                b = build_image(base + 2 * k + 1, 400, work)
                await self.run_program(f"reset_{tgt}_{rep}", b, phase_ns=rng.randint(1, 4),
                                       irq_rate=irq_rate(base + 2 * k + 1), seed=base + 2 * k + 1)


@pyuvm.test()
class DebugTest(BaseTest):
    """Random programs under a debugger. Each halt is checked on the spot:
      - halted at all, dcsr.cause = haltreq (3), and dpc a word address in the program
      - abstract reads of a few GPRs equal the register file (so everything older has
        written back), and a GPR write reads back, then is undone
      - CSR reads: misa, mstatus.MPP; dpc writes back to itself
      - system bus reads of RAM equal the data memory; a write reads back and is undone
      - 0-3 single steps: each one retires exactly one instruction or takes one trap, and
        stops with cause step (4); no interrupt is taken while stepping (stepie = 0)
      - when dpc is an ALU instruction followed by a load or store: a load/store trigger on
        that access, then a step, must halt on the access with cause trigger (2), not step,
        tdata1.hit set and dpc on the access (the trigger outranks the step)
    and the program then runs on to tohost against the ISS as usual."""
    tag = "debug"

    async def debugger(self, dbg, rng, name):
        d, u, mon = cocotb.top, cocotb.top.u_core, self.env.mon
        rf = cocotb.top.tb_rf
        dmem = u.dm.u_base_mem.mem
        while True:
            await ClockCycles(d.clk, rng.choice([1, 5, 20, 60, 150, rng.randint(1, 600)]))
            if self.env.sb.tohost is not None:
                return
            await dbg.halt()
            self.halts += 1
            dcsr = await dbg.reg_read(DCSR)
            if (dcsr >> 6) & 7 != 3:
                self.dbg_err.append(f"{name}: halted with dcsr.cause {(dcsr >> 6) & 7}, not haltreq")
            # a session does a random part of the work, so halts come often (each DMI access
            # is ~800 clocks of JTAG, and the programs run only a few thousand cycles)
            if rng.random() < 0.3:
                dpc = await dbg.reg_read(DPC)
                # a word address in the program: its code is below 0xC00 (rvgen), and far_jump
                # runs some of it at an aliased high pc (the memories alias every 4 KB)
                if dpc & 3 or (dpc & 0xFFF) >= 0xC00:
                    self.dbg_err.append(f"{name}: dpc {dpc:#x}")
                await dbg.reg_write(DPC, dpc)
            if rng.random() < 0.4:
                for r in rng.sample(range(1, 32), 2):
                    got = await dbg.gpr_read(r)
                    if got != int(rf[r].value):
                        self.dbg_err.append(f"{name}: x{r} reads {got:#x}, register file has {int(rf[r].value):#x}")
            if rng.random() < 0.3:
                r = rng.randint(1, 31)
                old = int(rf[r].value)
                v = rng.getrandbits(32)
                await dbg.gpr_write(r, v)
                if await dbg.gpr_read(r) != v:
                    self.dbg_err.append(f"{name}: x{r} write {v:#x} didn't read back")
                await dbg.gpr_write(r, old)
            if rng.random() < 0.15:
                if await dbg.reg_read(0x301) >> 30 != 1 or (await dbg.reg_read(0x300) >> 11) & 3 != 3:
                    self.dbg_err.append(f"{name}: misa/mstatus read wrong")
                if await dbg.try_reg(0x1020) != 3 or await dbg.try_reg(0xF11, True, 1) != 3:
                    self.dbg_err.append(f"{name}: a missing or read-only register didn't fail with cmderr 3")
            if rng.random() < 0.3:
                a = rng.randrange(0, 4096, 4)
                got = await dbg.mem_read(a)
                # with caches the current word may be only in the data cache (write-back), so
                # the RAM array is stale: compare with the ISS, which is up to the last store
                want = self.env.sb.iss._word(a) if CACHED else int(dmem[a >> 2].value)
                if got != want:
                    self.dbg_err.append(f"{name}: sb read {a:#x} = {got:#x}, memory has {want:#x}")
                if rng.random() < 0.5:
                    await dbg.mem_write(a, got ^ 0xFFFF, 1)
                    if await dbg.mem_read(a) != got ^ 0xFFFF:
                        self.dbg_err.append(f"{name}: sb halfword write at {a:#x} didn't read back")
                    await dbg.mem_write(a, got)
            await self.step_onto_trigger(dbg, name)
            nsteps = rng.choice([0, 1, 1, 2, 3, 6])
            # sometimes the next instruction is patched first, and put back after the steps
            patch = await self.patch_code(dbg, name) if nsteps and rng.random() < 0.5 else None
            if nsteps:
                await dbg.reg_write(DCSR, dcsr | 4)
            for _ in range(nsteps):
                ret0, exc0 = mon.retired, len(mon.exc_cycles)
                await dbg.resume()
                await dbg.wait(9, "halted after a step")
                dcsr = await dbg.reg_read(DCSR)
                n = (mon.retired - ret0) + (len(mon.exc_cycles) - exc0)
                if (dcsr >> 6) & 7 != 4 or n != 1:
                    self.dbg_err.append(f"{name}: a step ran {n} instructions/traps, cause {(dcsr >> 6) & 7}")
                self.steps += 1
            if nsteps:
                await dbg.reg_write(DCSR, dcsr & ~4)
            if patch:
                await self.poke_code(dbg, *patch)
            await dbg.resume()

    async def poke_code(self, dbg, a, w):
        """Writes one word over the system bus, and into the ISS's memory, which fetches from it."""
        await dbg.mem_write(a, w)
        self.env.sb.iss.ram[a:a + 4] = w.to_bytes(4, "little")

    async def patch_code(self, dbg, name):
        """Code the debugger writes while the hart is halted is what runs after the resume (a
        software breakpoint's ebreak, a loader): with caches, the write may sit dirty in the data
        cache and the old word in the instruction cache, so every resume cleans the one and
        invalidates the other. When dpc holds an ALU instruction writing one of the random code's
        working registers (x1..x26), it becomes xori rd, rd, 1 in the ISS's memory and the core's
        alike; the steps then run it, and the ISS comparison says which one the core fetched.
        jalr ignores bit 0 and misaligned loads/stores trap, so the program still ends. Returns
        what to put back after the steps."""
        dpc = await dbg.reg_read(DPC)
        iss = self.env.sb.iss
        if dpc & 3 or dpc >= 0xC00:     # the random programs' code (rvgen TEXT_LIMIT)
            return None
        old = await dbg.mem_read(dpc)
        if old != iss.peek(dpc):
            self.dbg_err.append(f"{name}: sb read of code at {dpc:#x} = {old:#x}, ISS has {iss.peek(dpc):#x}")
            return None
        rd = (old >> 7) & 31
        if old & 0x7F not in (0x13, 0x17, 0x33, 0x37) or not 1 <= rd <= 26:
            return None
        new = (1 << 20) | (rd << 15) | (4 << 12) | (rd << 7) | 0x13
        await self.poke_code(dbg, dpc, new)
        self.patches += 1
        return dpc, old

    async def step_onto_trigger(self, dbg, name):
        """A step that ends on a load or store a load/store trigger matches: both want to
        halt it, and the trigger outranks the step (spec 0.13.2 dcsr.cause priority), so the
        halt must say cause 2 and set tdata1.hit, with the access not done (dpc = its pc).
        Only tried when dpc holds a plain ALU instruction that doesn't write the access's base
        register, so the address is known before the step."""
        u = cocotb.top.u_core
        imem = u.u_instr_mem.u_base_mem.mem
        dpc = await dbg.reg_read(DPC)
        if dpc + 4 >= 4096:
            return
        if CACHED:      # code may have changed (rvgen smc, patch_code): the ISS has it all
            x, y = self.env.sb.iss.peek(dpc), self.env.sb.iss.peek(dpc + 4)
        else:
            x, y = int(imem[dpc >> 2].value), int(imem[(dpc >> 2) + 1].value)
        if x & 0x7F not in (0x13, 0x17, 0x33, 0x37) or y & 0x7F not in (0x03, 0x23):
            return
        base, is_ld = (y >> 15) & 31, (y & 0x7F) == 0x03
        if (x >> 7) & 31 == base:
            return
        imm = (y >> 20) if is_ld else (((y >> 25) << 5) | ((y >> 7) & 31))
        imm -= 4096 if imm & 2048 else 0
        addr = ((await dbg.gpr_read(base)) + imm) & 0xFFFFFFFF
        dcsr = await dbg.reg_read(DCSR)
        await dbg.reg_write(0x7A0, 0)                             # tselect 0
        await dbg.reg_write(0x7A2, addr)                          # tdata2
        await dbg.reg_write(0x7A1, (2 << 28) | (1 << 27) | (1 << 12) | (1 << 6) | (1 if is_ld else 2))
        await dbg.reg_write(DCSR, dcsr | 4)
        await dbg.resume()
        await dbg.wait(9, "halted after a step onto a trigger")
        dcsr2, dpc2, t1 = await dbg.reg_read(DCSR), await dbg.reg_read(DPC), await dbg.reg_read(0x7A1)
        await dbg.reg_write(0x7A1, 0)
        await dbg.reg_write(DCSR, dcsr2 & ~4)
        self.trig_steps += 1
        if (dcsr2 >> 6) & 7 != 2 or not (t1 >> 20) & 1 or dpc2 != dpc + 4:
            self.dbg_err.append(f"{name}: step from {dpc:#x} onto a {'load' if is_ld else 'store'} at "
                                f"{addr:#x} with a trigger: cause {(dcsr2 >> 6) & 7}, hit {(t1 >> 20) & 1}, "
                                f"dpc {dpc2:#x} (want 2, 1, {dpc + 4:#x})")

    def debug_build(self):
        return (os.environ.get("DEBUG") or "0") == "1"

    def check_phase(self):
        if self.debug_build():
            super().check_phase()

    def report_phase(self):
        if self.debug_build():
            super().report_phase()

    async def run_all(self):
        if not self.debug_build():
            # regress/cov-regress run every test on DEBUG=0 builds: nothing to debug there
            self.logger.info("DebugTest skipped: DEBUG=0 build (make -C dv dbg-regress)")
            return
        d = cocotb.top
        count = int((os.environ.get("RAND_COUNT") or "30"))
        base = int((os.environ.get("RAND_SEED") or "1")) + 300000
        length = int((os.environ.get("RAND_LEN") or "1200"))
        work = os.path.join(HERE, "..", "build", "rand")
        os.makedirs(work, exist_ok=True)
        self.halts = self.steps = self.trig_steps = self.patches = 0
        self.dbg_err = []
        global TIMEOUT
        TIMEOUT = max(TIMEOUT, 2000000)
        # The debug module has its own reset (dbg_rst_n), like on a board where the debugger
        # stays connected while the core is reset: attach once, keep it across programs.
        d.jtag_tck.value = 0
        d.jtag_tms.value = 1
        d.jtag_tdi.value = 0
        d.dbg_rst_n.value = 0
        await ClockCycles(d.clk, 3)
        d.dbg_rst_n.value = 1
        dbg = Debugger(d, hold=4)
        await dbg.attach()
        for seed in range(base, base + count):
            rng = random.Random(seed)
            dbg.j.hold = rng.choice([4, 5, 7])          # TCK must stay at or below clk / 8
            name = f"dbg_{seed}"
            nerr = len(self.dbg_err)
            await self.run_debugged(name, build_image(seed, length, work), dbg, rng, seed)
            if len(self.dbg_err) > nerr and name not in self.failures:
                self.failures.append(name)
            for e in self.dbg_err[nerr:nerr + 5]:
                self.logger.error(e)
        self.logger.info(f"debugger: {self.halts} halts, {self.steps} single steps, {self.patches} code patches, "
                         f"{self.trig_steps} steps onto a load/store trigger")
        assert self.halts > 0 and self.steps > 0, "the debugger never got to halt or step"

    async def run_debugged(self, name, image, dbg, rng, seed):
        """run_program, with the debugger at work while it runs. The debugger finishes the
        session it is in (resumes) before the final check, so it never edits a register
        while check_program reads it."""
        d, env = cocotb.top, self.env
        image = flag_slow(image)
        env.sb.start(image, self.cov)
        bad = await self.reset_core(image, 0, irq_rate(seed), seed)
        env.sb.errors += [f"reset: {b}" for b in bad]
        d.rst_n.value = 1
        env.mon.active = True
        start = env.mon.cycle

        async def session():
            try:
                await self.debugger(dbg, rng, name)
            except DebugError as e:
                self.dbg_err.append(f"{name}: {e}")
                env.sb.tohost = env.sb.tohost or -1
        task = cocotb.start_soon(session())
        while env.sb.tohost is None and env.mon.cycle - start < TIMEOUT:
            await ClockCycles(d.clk, 16)
        if env.sb.tohost is None:
            task.kill()
            dbg.j.hold = 4
            await dbg.attach()          # the TAP may have been left mid-shift
        else:
            await task
        await ClockCycles(d.clk, 8)
        env.mon.active = False
        self.check_program(name, env.mon.cycle - start)


# pyuvm registers each test as test_<n>, so TESTCASE=RandomTest finds the class instead of
# the cocotb test. Point the class names at the cocotb tests.
for _k, _v in list(globals().items()):
    if _k.startswith("test_") and getattr(_v, "name", None) in ("FirmwareTest", "RandomTest", "ResetTest", "DebugTest"):
        globals()[_v.name] = _v
        del globals()[_k]
