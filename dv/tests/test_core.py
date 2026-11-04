"""pyuvm tests for rv32i_core: every check compares the core against the ISS, event by event.

    FirmwareTest  the repo's asm and C suite (tests/build/*.bin), now scoreboarded per instruction
    RandomTest    constrained-random programs from rvgen, RAND_COUNT of them from RAND_SEED

Both write functional coverage to dv/build/coverage_<test>_<cfg>.json.
"""

import glob
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tb"))

import cocotb
import pyuvm
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge
from pyuvm import uvm_test, ConfigDB

from env import RV32IEnv, Coverage
from rvgen import Gen, assemble

REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
WORDS = 1024
TIMEOUT = int((os.environ.get("TIMEOUT_CYCLES") or "200000"))


class BaseTest(uvm_test):
    def build_phase(self):
        ConfigDB().set(None, "*", "DUT", cocotb.top)
        self.env = RV32IEnv("env", self)
        self.failures = []
        self.cov = Coverage()
        self.cfg = f"i{(os.environ.get('IMEM_SYNC') or '0')}d{(os.environ.get('DMEM_SYNC') or '0')}"
        self.ran = 0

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

    async def run_program(self, name, image):
        d = cocotb.top
        env = self.env
        d.rst_n.value = 0
        env.mon.active = False
        await FallingEdge(d.clk)
        self.load(image)
        env.slave.reset()
        env.sb.start(image, self.cov)
        await ClockCycles(d.clk, 3)
        await FallingEdge(d.clk)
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
                             f"{sb.iss.instret} instructions, {cycles} cycles")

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
                         f"holes: {rep['holes'] or 'none'}")
        self.logger.info(f"{self.ran - len(self.failures)}/{self.ran} programs passed")

    def check_phase(self):
        assert self.ran > 0, "no programs ran"
        assert not self.failures, f"{len(self.failures)} failed: {self.failures[:10]}"


@pyuvm.test()
class FirmwareTest(BaseTest):
    tag = "firmware"

    async def run_all(self):
        bins = sorted(glob.glob(os.path.join(REPO, "tests", "build", "*.bin")))
        only = os.environ.get("TEST")
        if only:
            bins = [b for b in bins if os.path.basename(b)[:-4] == only]
        for b in bins:
            with open(b, "rb") as f:
                await self.run_program(os.path.basename(b)[:-4], f.read())


@pyuvm.test()
class RandomTest(BaseTest):
    tag = "random"

    async def run_all(self):
        count = int((os.environ.get("RAND_COUNT") or "50"))
        base = int((os.environ.get("RAND_SEED") or "1"))
        length = int((os.environ.get("RAND_LEN") or "300"))
        work = os.path.join(HERE, "..", "build", "rand")
        os.makedirs(work, exist_ok=True)
        for seed in range(base, base + count):
            name = f"rand_{seed}"
            image = assemble(Gen(seed, length).build(), work, name)
            await self.run_program(name, image)
