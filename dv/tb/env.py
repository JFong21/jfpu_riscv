"""pyuvm environment for rv32i_core.

    RV32IEnv
      WbSlave        reactive Wishbone B4 slave: 16 rw registers, next-cycle ack, protocol checks
      RetireMonitor  publishes register writes and stores as they leave the pipeline
      Scoreboard     steps the ISS in lockstep and compares every event
      Coverage       functional coverage over the instruction stream the ISS executed

The ISS and the core are compared per event stream. Register writes leave WB in
program order, and stores leave MEM in program order. The two streams interleave
differently from the ISS, since a store reaches MEM while the instruction ahead
of it is still in WB, so each stream is checked on its own.
"""

import collections
import json

import cocotb
from cocotb.triggers import FallingEdge, RisingEdge
from pyuvm import (uvm_component, uvm_env, uvm_analysis_port, uvm_subscriber,
                   ConfigDB)

from iss import RV32I, IO_BASE, IO_MASK, IO_REGS, TOHOST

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

    def reset(self):
        self.regs = [0] * IO_REGS
        self.violations = []
        self.requests = 0

    def violate(self, what, adr):
        if len(self.violations) < 10:
            self.violations.append(f"{what} (adr=0x{adr:08x})")

    async def run_phase(self):
        d = self.dut
        d.wb_ack_i.value = 0
        d.wb_dat_i.value = 0
        d.wb_stall_i.value = 0
        acking = False
        while True:
            # what the master presents for the coming edge
            await FallingEdge(d.clk)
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
                if we and idx < IO_REGS:
                    v = self.regs[idx]
                    for i in range(4):
                        if sel >> i & 1:
                            v = (v & ~(0xFF << 8 * i)) | (dat & (0xFF << 8 * i))
                    self.regs[idx] = v & MASK32
                elif not we and idx < IO_REGS:
                    rdata = self.regs[idx]
            # the request is taken on this edge; ack it for the cycle after
            await RisingEdge(d.clk)
            d.wb_ack_i.value = 1 if stb else 0
            d.wb_dat_i.value = rdata
            acking = bool(stb)


# ---------------------------------------------------------------- monitor
class RetireMonitor(uvm_component):
    def build_phase(self):
        self.dut = ConfigDB().get(self, "", "DUT")
        self.ap = uvm_analysis_port("ap", self)
        self.cycle = 0
        self.retired = 0
        self.active = False

    async def run_phase(self):
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            self.cycle += 1
            if not self.active or not int(d.rst_n.value):
                continue
            if int(d.tr_ret.value):
                self.retired += 1
            if int(d.tr_st_we.value):
                self.ap.write(Event("st", int(d.tr_st_addr.value), int(d.tr_st_data.value),
                                    int(d.tr_st_funct3.value), self.cycle))
            if int(d.tr_rf_we.value):
                self.ap.write(Event("rf", int(d.tr_rf_rd.value), int(d.tr_rf_data.value),
                                    None, self.cycle))


# ---------------------------------------------------------------- coverage
class Coverage:
    """Plain-Python covergroups, sampled from the ISS's dynamic instruction stream."""

    MNEMONICS = {
        (0x33, 0, 0): "add", (0x33, 0, 0x20): "sub", (0x33, 1, 0): "sll", (0x33, 2, 0): "slt",
        (0x33, 3, 0): "sltu", (0x33, 4, 0): "xor", (0x33, 5, 0): "srl", (0x33, 5, 0x20): "sra",
        (0x33, 6, 0): "or", (0x33, 7, 0): "and",
    }
    I_ALU = {0: "addi", 2: "slti", 3: "sltiu", 4: "xori", 6: "ori", 7: "andi", 1: "slli"}
    BR = {0: "beq", 1: "bne", 4: "blt", 5: "bge", 6: "bltu", 7: "bgeu"}
    LD = {0: "lb", 1: "lh", 2: "lw", 4: "lbu", 5: "lhu"}
    ST = {0: "sb", 1: "sh", 2: "sw"}

    def __init__(self):
        self.bins = collections.Counter()
        self.last_write = {}     # reg -> dynamic index of the last producer
        self.last_was_load = None
        self.idx = 0

    @classmethod
    def all_bins(cls):
        names = list(cls.MNEMONICS.values()) + list(cls.I_ALU.values()) + ["srli", "srai"]
        names += list(cls.LD.values()) + list(cls.ST.values())
        names += ["lui", "auipc", "jal", "jalr"]
        b = [f"op:{n}" for n in names]
        b += [f"br:{n}:{t}" for n in cls.BR.values() for t in ("taken", "not_taken")]
        b += [f"raw:{s}:d{d}" for s in ("rs1", "rs2") for d in (1, 2, 3)]
        b += ["hazard:load_use_rs1", "hazard:load_use_rs2", "rd:x0", "src:x0",
              "mem:io_load", "mem:io_store", "mem:misaligned_half_lane", "mem:byte_lane3"]
        return b

    def name(self, ins):
        op, f3, f7 = ins & 0x7F, (ins >> 12) & 7, ins >> 25
        if op == 0x33:
            return self.MNEMONICS.get((op, f3, f7))
        if op == 0x13:
            if f3 == 5:
                return "srai" if f7 == 0x20 else "srli"
            return self.I_ALU.get(f3)
        if op == 0x03:
            return self.LD.get(f3)
        if op == 0x23:
            return self.ST.get(f3)
        return {0x37: "lui", 0x17: "auipc", 0x6F: "jal", 0x67: "jalr", 0x63: "branch"}.get(op)

    def sample(self, pc, ins, next_pc, regs_before):
        op = ins & 0x7F
        rd, rs1, rs2, f3 = (ins >> 7) & 31, (ins >> 15) & 31, (ins >> 20) & 31, (ins >> 12) & 7
        n = self.name(ins)
        if n == "branch":
            self.bins[f"br:{self.BR.get(f3)}:{'taken' if next_pc != pc + 4 else 'not_taken'}"] += 1
        elif n:
            self.bins[f"op:{n}"] += 1
        uses1 = op in (0x33, 0x13, 0x03, 0x23, 0x63, 0x67)
        uses2 = op in (0x33, 0x23, 0x63)
        for s, r, used in (("rs1", rs1, uses1), ("rs2", rs2, uses2)):
            if not used:
                continue
            if r == 0:
                self.bins["src:x0"] += 1
                continue
            if r in self.last_write:
                d = self.idx - self.last_write[r]
                if d <= 3:
                    self.bins[f"raw:{s}:d{d}"] += 1
                if d == 1 and self.last_was_load == r:
                    self.bins[f"hazard:load_use_{s}"] += 1
        if op in (0x03, 0x23):
            imm = ((ins >> 20) if op == 0x03 else (((ins >> 25) << 5) | rd))
            imm = imm - 4096 if imm & 0x800 else imm
            addr = (regs_before[rs1] + imm) & MASK32
            io = (addr & IO_MASK) == IO_BASE
            if io:
                self.bins["mem:io_load" if op == 0x03 else "mem:io_store"] += 1
            if f3 & 3 == 1 and addr & 2:
                self.bins["mem:misaligned_half_lane"] += 1
            if f3 & 3 == 0 and addr & 3 == 3:
                self.bins["mem:byte_lane3"] += 1
        writes = op in (0x33, 0x13, 0x03, 0x37, 0x17, 0x6F, 0x67)
        if writes and rd == 0:
            self.bins["rd:x0"] += 1
        if writes and rd != 0:
            self.last_write[rd] = self.idx
        self.last_was_load = rd if (op == 0x03 and rd != 0) else None
        self.idx += 1

    def merge(self, other):
        self.bins.update(other.bins)

    def report(self):
        allb = self.all_bins()
        hit = [b for b in allb if self.bins.get(b)]
        return {"hit": len(hit), "total": len(allb),
                "percent": round(100.0 * len(hit) / len(allb), 1),
                "holes": [b for b in allb if not self.bins.get(b)],
                "bins": dict(sorted(self.bins.items()))}


# ---------------------------------------------------------------- scoreboard
class Scoreboard(uvm_subscriber):
    MAX_RUNAHEAD = 10000

    def build_phase(self):
        self.iss = None
        self.cov = None

    def start(self, image, cov):
        self.iss = RV32I(image)
        self.cov = cov
        self.exp = {"rf": collections.deque(), "st": collections.deque()}
        self.matched = 0
        self.errors = []
        self.tohost = None
        self.history = collections.deque(maxlen=8)

    def _step(self):
        regs = list(self.iss.x)
        pc, ins, events = self.iss.step()
        self.history.append((pc, ins))
        if self.cov:
            self.cov.sample(pc, ins, self.iss.pc, regs)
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
