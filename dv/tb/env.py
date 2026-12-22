"""pyuvm environment for rv32i_core.

    RV32IEnv
      WbSlave        reactive Wishbone B4 slave: 16 rw registers, next-cycle ack, protocol checks.
                     Also the external interrupt source: irq_ext_i rises at random (irq_rate a
                     cycle) or on a write of bit 0 to register 14, and falls on the edge that
                     takes a write to register 15, the way a device's flop would
      RetireMonitor  publishes register writes and stores as they leave the pipeline
      Scoreboard     steps the ISS in lockstep and compares every event
      fcov.Coverage  functional coverage: the ISS's instruction stream, the RTL's pipeline
                     events (rv32i_tb_top cov_ev) and the Wishbone requests the slave takes

Interrupts: the monitor reports each one the core takes, with the number of instructions
that retire ahead of it, and the scoreboard has the ISS take it at that same point.

The ISS and the core are compared per event stream. Register writes leave WB in
program order, and stores leave MEM in program order. The two streams interleave
differently from the ISS, since a store reaches MEM while the instruction ahead
of it is still in WB, so each stream is checked on its own.
"""

import collections
import os
import json

import cocotb
from cocotb.triggers import FallingEdge, RisingEdge
from pyuvm import (uvm_component, uvm_env, uvm_analysis_port, uvm_subscriber,
                   ConfigDB)

import random

from iss import RV32I, IO_BASE, IO_MASK, IO_REGS, TOHOST, illegal_reason
from fcov import Coverage, PIPE_EVENTS  # noqa: F401  (Coverage re-exported for the tests)

MASK32 = 0xFFFFFFFF


class Event:
    __slots__ = ("kind", "a", "b", "c", "cycle")

    def __init__(self, kind, a, b, c=None, cycle=0):
        self.kind, self.a, self.b, self.c, self.cycle = kind, a, b, c, cycle

    def key(self):
        return (self.kind, self.a, self.b, self.c)

    def __str__(self):
        if self.kind == "rf":
            return f"x{self.a} <= 0x{self.b:08x}"
        return f"store[{['b', 'h', 'w'][self.c & 3]}] 0x{self.a:08x} <= 0x{self.b:08x}"


# ---------------------------------------------------------------- Wishbone slave
class WbSlave(uvm_component):
    """Acks every request on the next cycle, which is what rv32i_core needs."""

    def build_phase(self):
        self.dut = ConfigDB().get(self, "", "DUT")
        self.regs = [0] * IO_REGS
        self.violations = []
        self.requests = 0
        self.cov = None
        self.irq_rate = 0.0
        self.irq = 0
        self.rng = random.Random(0)

    def reset(self, irq_rate=0.0, seed=0):
        self.regs = [0] * IO_REGS
        self.violations = []
        self.requests = 0
        self.irq_rate = irq_rate
        self.rng = random.Random(seed)
        self.irq = 0
        self.dut.irq_ext_i.value = 0

    def violate(self, what, adr):
        if len(self.violations) < 10:
            self.violations.append(f"{what} (adr=0x{adr:08x})")

    async def run_phase(self):
        d = self.dut
        d.wb_ack_i.value = 0
        d.wb_dat_i.value = 0
        d.wb_stall_i.value = 0
        d.irq_ext_i.value = 0
        acking = False
        while True:
            # what the master presents for the coming edge
            await FallingEdge(d.clk)
            if not int(d.rst_n.value):
                # reset ends any cycle in flight (B4 3.1.1): no ack after it, no checks
                acking = False
                await RisingEdge(d.clk)
                d.wb_ack_i.value = 0
                self.irq = 0
                d.irq_ext_i.value = 0
                continue
            stb, cyc = int(d.wb_stb_o.value), int(d.wb_cyc_o.value)
            we, adr = int(d.wb_we_o.value), int(d.wb_adr_o.value)
            sel, dat = int(d.wb_sel_o.value), int(d.wb_dat_o.value)
            if acking and not cyc:
                self.violate("cyc dropped before the ack", adr)
            if stb:
                if not cyc:
                    self.violate("stb without cyc", adr)
                if adr & 3:
                    self.violate("adr not word-aligned", adr)
                if (adr & IO_MASK) != IO_BASE:
                    self.violate("request outside IO space", adr)
                if sel == 0:
                    self.violate("request with sel=0", adr)
            idx = ((adr - IO_BASE) & MASK32) >> 2
            rdata = 0
            if stb:
                self.requests += 1
                if self.cov:
                    self.cov.sample_wb(we, sel)
                if we and sel not in (1, 2, 4, 8, 3, 12, 15):
                    self.violate(f"write with sel={sel:04b}, not a b/h/w lane set", adr)
                if we and idx < IO_REGS:
                    v = self.regs[idx]
                    for i in range(4):
                        if sel >> i & 1:
                            v = (v & ~(0xFF << 8 * i)) | (dat & (0xFF << 8 * i))
                    self.regs[idx] = v & MASK32
                elif not we and idx < IO_REGS:
                    rdata = self.regs[idx]
            elif self.cov:
                self.cov.wb_idle()
            # the request is taken on this edge; ack it for the cycle after
            await RisingEdge(d.clk)
            d.wb_ack_i.value = 1 if stb else 0
            d.wb_dat_i.value = rdata
            acking = bool(stb)
            # the interrupt line is a flop: it changes on the edge, like the ack
            if stb and we and idx == 15:
                self.irq = 0
            elif stb and we and idx == 14 and (sel & 1) and (dat & 1):
                self.irq = 1
            elif not self.irq and self.irq_rate and self.rng.random() < self.irq_rate:
                self.irq = 1
            d.irq_ext_i.value = self.irq


# ---------------------------------------------------------------- monitor
class RetireMonitor(uvm_component):
    def build_phase(self):
        self.dut = ConfigDB().get(self, "", "DUT")
        self.ap = uvm_analysis_port("ap", self)
        self.cycle = 0
        self.retired = 0
        self.active = False
        self.cov = None
        self.sb = None          # interrupts go straight to the scoreboard

    async def run_phase(self):
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            self.cycle += 1
            if not self.active or not int(d.rst_n.value):
                continue
            if int(d.tr_ret.value):
                self.retired += 1
            if self.cov:
                ev = int(d.cov_ev.value)
                if ev:
                    self.cov.sample_pipe(ev)
            if int(d.tr_irq.value) and self.sb:
                # what retires ahead of it: everything through WB this cycle, plus MEM's
                self.sb.interrupt(self.retired + int(d.tr_mem_v.value), int(d.tr_irq_pc.value),
                                  int(d.tr_irq_code.value), self.cycle)
            # WB before MEM: the register write is the older instruction, and a volatile
            # read has to be settled before the ISS steps anything that uses it
            if int(d.tr_rf_we.value):
                self.ap.write(Event("rf", int(d.tr_rf_rd.value), int(d.tr_rf_data.value),
                                    None, self.cycle))
            if int(d.tr_st_we.value):
                self.ap.write(Event("st", int(d.tr_st_addr.value), int(d.tr_st_data.value),
                                    int(d.tr_st_funct3.value), self.cycle))


# ---------------------------------------------------------------- scoreboard
class Scoreboard(uvm_subscriber):
    MAX_RUNAHEAD = 10000

    def build_phase(self):
        self.iss = None
        self.cov = None

    def start(self, image, cov):
        self.iss = RV32I(image)
        self.cov = cov
        if cov:
            cov.new_program()
        self.exp = {"rf": collections.deque(), "st": collections.deque()}
        self.matched = 0
        self.errors = []
        self.tohost = None
        self.history = collections.deque(maxlen=8)
        self.irqs = collections.deque()      # (retired index, pc, code, cycle) from the core
        self.n_irq = 0

    def interrupt(self, idx, pc, code, cycle):
        if self.iss is None or self.tohost == -1:
            return
        if self.iss.retired > idx:
            self.errors.append(f"cycle {cycle}: core took interrupt {code} at pc {pc:#x} after "
                               f"{idx} instructions, but the ISS is already at {self.iss.retired}")
            self.tohost = -1
            return
        self.irqs.append((idx, pc, code, cycle))
        if os.environ.get("IRQ_DEBUG"):
            print(f"IRQ cycle {cycle} idx {idx} pc {pc:#x} code {code}")

    def _take_irq(self):
        idx, pc, code, cycle = self.irqs.popleft()
        if self.iss.pc != pc:
            self.errors.append(f"cycle {cycle}: core took interrupt {code} at pc {pc:#x}, "
                               f"the ISS is at pc {self.iss.pc:#x} after {idx} instructions")
            self.tohost = -1
            return
        why = self.iss.take_interrupt(code)
        if why:
            self.errors.append(f"cycle {cycle}: pc {pc:#x}: {why}")
        self.n_irq += 1
        if self.cov:
            self.cov.sample_trap("irq", code, self.iss.last_trap[2], pc)

    def _step(self):
        while self.irqs and self.irqs[0][0] == self.iss.retired and self.tohost != -1:
            self._take_irq()
        regs = list(self.iss.x)
        mpie = self.iss.mpie
        pc, ins, events = self.iss.step()
        self.history.append((pc, ins))
        if self.cov and self.iss.last_trap:
            kind, code, vec = self.iss.last_trap
            self.cov.sample_trap(kind, code, vec, pc, ins,
                                 illegal_reason(ins) if code == 2 else None)
        elif self.cov:
            nxt = self.iss.pc
            self.cov.sample_insn(pc, ins, nxt, regs, self.iss.x)
            if ins == 0x30200073:
                self.cov.sample_mret(mpie, nxt)
            if nxt != ((pc + 4) & MASK32):
                # the two words fetched behind a redirect, which the flush has to kill
                tgt = self.iss.peek(nxt)
                self.cov.sample_squash(1, self.iss.peek(pc + 4), tgt)
                self.cov.sample_squash(2, self.iss.peek(pc + 8), tgt)
        for e in events:
            self.exp[e[0]].append((Event(*e), pc, ins))

    def write(self, act):
        if self.iss is None or self.tohost == -1:
            return
        q = self.exp[act.kind]
        if self.tohost is not None and not q:
            return      # past the end: only the older writes still draining out get checked
        n = 0
        while not q:
            self._step()
            n += 1
            if n > self.MAX_RUNAHEAD:
                self.errors.append(f"cycle {act.cycle}: core produced {act} but the ISS ran "
                                   f"{n} instructions without a matching event")
                self.tohost = -1
                return
        exp, pc, ins = q.popleft()
        if exp.c == "volatile" and exp.kind == "rf" and exp.a == act.a:
            # a counter, mip or timer read: the core's value stands, and the ISS carries on with it
            self.iss.set_reg(act.a, act.b)
            self.matched += 1
            return
        if exp.key() != act.key():
            ctx = ", ".join(f"{p:#x}:{i:08x}" for p, i in self.history)
            self.errors.append(f"cycle {act.cycle}: pc {pc:#06x} ({ins:08x}) expected "
                               f"{exp}, core did {act}   [recent ISS: {ctx}]")
            if len(self.errors) >= 5:
                self.tohost = -1
            return
        self.matched += 1
        if act.kind == "st" and act.a == TOHOST:
            self.tohost = act.b


class RV32IEnv(uvm_env):
    def build_phase(self):
        self.slave = WbSlave("slave", self)
        self.mon = RetireMonitor("mon", self)
        self.sb = Scoreboard("sb", self)

    def connect_phase(self):
        self.mon.ap.connect(self.sb.analysis_export)
        self.mon.sb = self.sb
