"""pyuvm tests for rv32i_core: every check compares the core against the ISS, event by event.

    FirmwareTest  the repo's asm and C suite (tests/build/*.bin), now scoreboarded per instruction
    RandomTest    constrained-random programs from rvgen, RAND_COUNT of them from RAND_SEED
    ResetTest     resets a running program at chosen moments (Wishbone cycle open, stall,
                  redirect, bus wait), checks the core goes quiet and comes back clean, then runs a
                  fresh program to completion against the ISS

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

REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def irq_rate(seed):
    """How often the testbench raises the external interrupt, per cycle, for one program:
    a third get none, the rest a light or a heavy storm."""
    return random.Random(seed * 7919).choice([0.0, 0.0, 0.002, 0.01, 0.03, 0.05])
WORDS = 1024
TIMEOUT = int((os.environ.get("TIMEOUT_CYCLES") or "200000"))


class BaseTest(uvm_test):
    def build_phase(self):
        ConfigDB().set(None, "*", "DUT", cocotb.top)
        self.env = RV32IEnv("env", self)
        self.failures = []
        self.cfg = f"i{(os.environ.get('IMEM_SYNC') or '0')}d{(os.environ.get('DMEM_SYNC') or '0')}"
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
        if int(u.dp.pc.value):
            why.append(f"pc {int(u.dp.pc.value):#x} during reset")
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
        self.env.mon.restart()
        bad = []
        for _ in range(3):
            bad += self.reset_errors()
            await FallingEdge(d.clk)
        bad += self.reset_errors()
        rf = d.u_core.dp.u_regfile.reg_list
        dirty = [r for r in range(1, 32) if int(rf[r].value)]
        if dirty:
            bad.append(f"registers not cleared by reset: {['x%d' % r for r in dirty[:6]]}")
        elif self.cov:
            self.cov.hit("reset:rf_cleared")
        return sorted(set(bad))

    async def run_program(self, name, image, phase_ns=0, irq_rate=0.0, seed=0):
        d = cocotb.top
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
        elif sb.tohost != 1 and not why:
            why.append(f"program reported failure, tohost={sb.tohost:#x} "
                       f"(subtest {sb.tohost >> 1})")
        leftover = [str(e) for q in sb.exp.values() for e, _, _ in q]
        if leftover and not why:
            why.append(f"ISS events the core never produced: {leftover[:4]}")
        if not why:
            rf = d.u_core.dp.u_regfile.reg_list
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
            return int(u.dp.load_use.value) == 1
        if tgt == "during_redirect":
            return int(u.dp.redirect_taken.value) == 1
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


# pyuvm registers each test as test_<n>, so TESTCASE=RandomTest finds the class instead of
# the cocotb test. Point the class names at the cocotb tests.
for _k, _v in list(globals().items()):
    if _k.startswith("test_") and getattr(_v, "name", None) in ("FirmwareTest", "RandomTest", "ResetTest"):
        globals()[_v.name] = _v
        del globals()[_k]
