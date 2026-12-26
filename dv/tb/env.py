"""pyuvm environment for rv32i_core.

    RV32IEnv
      WbSlave        reactive Wishbone B4 slave: 16 rw registers, protocol checks, and wait
                     states: per program a profile (waits()) says how often it raises stall_i
                     on a request and how late it acks. Also the external interrupt source: irq_ext_i rises at random (irq_rate a
                     cycle) or on a write of bit 0 to register 14, and falls on the edge that
                     takes a write to register 15, the way a device's flop would
      RetireMonitor  publishes register writes and stores as they leave the pipeline
      Scoreboard     steps the ISS in lockstep and compares every event
      fcov.Coverage  functional coverage: the ISS's instruction stream, the RTL's pipeline
                     events (rv32i_tb_top cov_ev) and the Wishbone requests the slave takes

Interrupts: the monitor reports each one the core takes, with the number of instructions
that retire ahead of it, and the scoreboard has the ISS take it at that same point.

Bus waits freeze the whole pipeline (rv32i_dbus stall). The trace in rv32i_tb_top only counts
what moves, and the monitor records which cycles were frozen, so the ISS knows when a timer
load really left MEM.

Time: the monitor also runs TimerModel, a cycle-accurate model of the core's CLINT fed by the
stores the core makes, and records the cycle each instruction was in EX. That clock lets the
ISS predict every time-dependent read exactly (mcycle, time, mip, timer loads), check that an
interrupt the core took was the one due in that cycle, and flag an instruction that ran while
one was due. The model's mtip, msip and mtime are also compared with the core's every cycle.

The ISS and the core are compared per event stream. Register writes leave WB in
program order, and stores leave MEM in program order. The two streams interleave
differently from the ISS, since a store reaches MEM while the instruction ahead
of it is still in WB, so each stream is checked on its own.
"""

import collections
import json

import cocotb
from cocotb.triggers import FallingEdge, RisingEdge
import cocotb as _cocotb
from pyuvm import (uvm_component, uvm_env, uvm_analysis_port, uvm_subscriber,
                   ConfigDB)

import random

from iss import RV32I, IO_BASE, IO_MASK, IO_REGS, TOHOST, TIMER_BASE, illegal_reason, is_timer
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
# wait-state profiles: (chance stall_i is high in a cycle, chance an ack is late,
#                       latest ack in cycles after the request is taken)
WAIT_PROFILES = {
    "none":  (0.0, 0.0, 1),             # ack the next cycle, never stall: the old timing
    "light": (0.2, 0.3, 3),
    "heavy": (0.5, 0.7, 8),
}


def waits(seed):
    """The wait-state profile for one program: a third with none, the rest light or heavy."""
    return random.Random(seed * 104729 + 7).choice(["none", "none", "light", "heavy", "heavy",
                                                    "light"])


class WbSlave(uvm_component):
    """A Wishbone B4 pipelined slave with random wait states. stall_i is a flop, high or low
    at random each cycle whether or not there is a request (the core must ignore it when
    there isn't); a request is taken on the first edge it meets with stall_i low (writes land,
    the read data is fixed then), and acked 1..N cycles later. Everything this slave drives
    changes on the rising edge, so the monitor's falling-edge samples never race it. The
    interrupt line changes on the edge that takes the request."""

    def build_phase(self):
        self.dut = ConfigDB().get(self, "", "DUT")
        self.regs = [0] * IO_REGS
        self.violations = []
        self.requests = 0
        self.cov = None
        self.irq_rate = 0.0
        self.irq = 0
        self.rng = random.Random(0)
        self.profile = WAIT_PROFILES["none"]

    def reset(self, irq_rate=0.0, seed=0, wait="none"):
        self.regs = [0] * IO_REGS
        self.violations = []
        self.requests = 0
        self.irq_rate = irq_rate
        self.rng = random.Random(seed)
        self.profile = WAIT_PROFILES[wait]
        self.irq = 0
        self.dut.irq_ext_i.value = 0

    def violate(self, what, adr):
        if len(self.violations) < 10:
            self.violations.append(f"{what} (adr=0x{adr:08x})")

    def _ack_delay(self):
        _, p_late, n_ack = self.profile
        return self.rng.randint(2, n_ack) if n_ack > 1 and self.rng.random() < p_late else 1

    async def run_phase(self):
        d = self.dut
        d.wb_ack_i.value = 0
        d.wb_dat_i.value = 0
        d.wb_stall_i.value = 0
        d.irq_ext_i.value = 0
        out = None          # [cycles until the ack, read data] for the request taken
        while True:
            # what the master presents for the coming edge
            await FallingEdge(d.clk)
            if not int(d.rst_n.value):
                # reset ends any cycle in flight (B4 3.1.1): no ack after it, no checks
                out = None
                d.wb_stall_i.value = 0
                await RisingEdge(d.clk)
                d.wb_ack_i.value = 0
                self.irq = 0
                d.irq_ext_i.value = 0
                continue
            stb, cyc = int(d.wb_stb_o.value), int(d.wb_cyc_o.value)
            we, adr = int(d.wb_we_o.value), int(d.wb_adr_o.value)
            sel, dat = int(d.wb_sel_o.value), int(d.wb_dat_o.value)
            acked_now = int(d.wb_ack_i.value)
            if out is not None and not cyc:
                self.violate("cyc dropped before the ack", adr)
            if stb and out is not None and not acked_now:
                self.violate("a second request while one waits for its ack", adr)
            if stb:
                if not cyc:
                    self.violate("stb without cyc", adr)
                if adr & 3:
                    self.violate("adr not word-aligned", adr)
                if (adr & IO_MASK) != IO_BASE:
                    self.violate("request outside IO space", adr)
                if sel == 0:
                    self.violate("request with sel=0", adr)
            take = stb and not int(d.wb_stall_i.value)
            idx = ((adr - IO_BASE) & MASK32) >> 2
            if take:
                self.requests += 1
                if self.cov:
                    self.cov.sample_wb(we, sel)
                if we and sel not in (1, 2, 4, 8, 3, 12, 15):
                    self.violate(f"write with sel={sel:04b}, not a b/h/w lane set", adr)
                rdata = 0
                if we and idx < IO_REGS:
                    v = self.regs[idx]
                    for i in range(4):
                        if sel >> i & 1:
                            v = (v & ~(0xFF << 8 * i)) | (dat & (0xFF << 8 * i))
                    self.regs[idx] = v & MASK32
                elif not we and idx < IO_REGS:
                    rdata = self.regs[idx]
                # the bus only hears of a request once it is taken; outstanding ones ahead
                # of it were acked by now (checked above)
                out = [self._ack_delay(), rdata]
            elif self.cov and not stb:
                self.cov.wb_idle()
            await RisingEdge(d.clk)
            # the ack, a flop: high for one cycle, `delay` cycles after the request was taken
            ack = 0
            if out is not None:
                out[0] -= 1
                if out[0] == 0:
                    ack = 1
                    d.wb_dat_i.value = out[1]
                    out = None
            d.wb_ack_i.value = ack
            d.wb_stall_i.value = int(self.profile[0] > 0 and self.rng.random() < self.profile[0])
            # the interrupt line is a flop: it changes on the edge that takes the request
            if take and we and idx == 15:
                self.irq = 0
            elif take and we and idx == 14 and (sel & 1) and (dat & 1):
                self.irq = 1
            elif not self.irq and self.irq_rate and self.rng.random() < self.irq_rate:
                self.irq = 1
            d.irq_ext_i.value = self.irq


# ---------------------------------------------------------------- timer model
class TimerModel:
    """rv32i_timer with TIMER_DIV = 1, written from the spec rather than the RTL: mtime counts
    every clock out of reset, a store to it replaces that clock's count, mtimecmp resets to
    all ones, the timer interrupt is pending while mtime >= mtimecmp, msip is bit 0.
    `free` counts clocks since reset, for mcycle. State is what the flops hold in a cycle;
    step() applies the store that was in MEM during it."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.mtime, self.mtimecmp, self.msip, self.mtip, self.free = 0, (1 << 64) - 1, 0, 0, 0

    @staticmethod
    def _merge(old, data, lanes):
        for i in range(4):
            if lanes >> i & 1:
                old = (old & ~(0xFF << 8 * i)) | (data & (0xFF << 8 * i))
        return old & MASK32

    def step(self, store):
        mtime = (self.mtime + 1) & ((1 << 64) - 1)
        cmp, msip = self.mtimecmp, self.msip
        if store:
            addr, value, f3 = store
            size = {0: 1, 1: 2, 2: 4}[f3 & 3]
            off = addr & 3 & ~(size - 1)
            lanes = ((1 << size) - 1) << off
            data = (value << (8 * off)) & MASK32
            reg = (addr - TIMER_BASE) & 0xFFFC
            lo, hi = self.mtime & MASK32, self.mtime >> 32
            if reg == 0xBFF8:
                mtime = (hi << 32) | self._merge(lo, data, lanes)
            elif reg == 0xBFFC:
                mtime = (self._merge(hi, data, lanes) << 32) | lo
            elif reg == 0x4000:
                cmp = (cmp & ~MASK32) | self._merge(cmp & MASK32, data, lanes)
            elif reg == 0x4004:
                cmp = (self._merge(cmp >> 32, data, lanes) << 32) | (cmp & MASK32)
            elif reg == 0x0000 and lanes & 1:
                msip = data & 1
        self.mtime, self.mtimecmp, self.msip = mtime, cmp, msip
        self.mtip = int(mtime >= cmp)
        self.free += 1

    def state(self, ext):
        return {"mtime": self.mtime, "mtimecmp": self.mtimecmp, "msip": self.msip,
                "mtip": self.mtip, "free": self.free, "ext": ext}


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
        self.timer = TimerModel()
        self.hist = {}          # cycle -> TimerModel.state()
        self.hist_keys = collections.deque()   # the cycles hist holds, oldest first
        self.restart()

    def restart(self):
        """A new program: the EX clock starts again (the core is in reset)."""
        self.retired = 0
        self.ex_cycles = []     # cycle each retired instruction was in EX, in order
        self.exc_cycles = []    # cycle each exception was taken, in order
        self.timer_errors = 0

    async def _rise(self):
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            self.rst_at_rise = int(d.rst_n.value)

    def _timer_check(self, d):
        st = self.timer
        got = (int(d.tr_mtip.value), int(d.tr_msip.value), int(d.tr_mtime.value))
        want = (st.mtip, st.msip, st.mtime)
        if got != want and self.sb and self.sb.iss is not None and self.timer_errors < 3:
            self.timer_errors += 1
            self.sb.errors.append(f"cycle {self.cycle}: timer (mtip, msip, mtime) = {got}, "
                                  f"the model has {want}")
            self.sb.tohost = -1

    async def run_phase(self):
        d = self.dut
        self.rst_at_rise = 0
        _cocotb.start_soon(self._rise())
        pending = None
        while True:
            await FallingEdge(d.clk)
            self.cycle += 1
            # the timer model: the edge that just passed either was in reset or took
            # last cycle's store
            if not int(d.rst_n.value) or not self.rst_at_rise:
                self.timer.reset()
            else:
                self.timer.step(pending)
            pending = None
            if not int(d.tr_dhalt.value):
                self.hist[self.cycle] = self.timer.state(int(d.irq_ext_i.value))
                self.hist[self.cycle]["stall"] = int(d.tr_stall.value)
                self.hist[self.cycle]["dstep"] = int(d.tr_dstep.value)
                self.hist_keys.append(self.cycle)
            # keep the last 20000 cycles the core wasn't halted in (DebugTest): the ISS steps
            # lazily, on events, so after a long debugger halt it still asks about cycles from
            # before it. Halted cycles have no instruction in EX, so it never asks about those
            if len(self.hist_keys) > 20000:
                self.hist.pop(self.hist_keys.popleft(), None)
            if int(d.tr_st_we.value) and is_timer(int(d.tr_st_addr.value)):
                pending = (int(d.tr_st_addr.value), int(d.tr_st_data.value),
                           int(d.tr_st_funct3.value))
            if not self.active or not int(d.rst_n.value):
                continue
            self._timer_check(d)
            # (ISSUE=2: the second lane of a pair commits in the same EX cycle, and retires
            # after the first)
            if int(d.tr_ex_ret.value):
                self.ex_cycles.append(self.cycle)
            if int(d.tr_ex_ret2.value):
                self.ex_cycles.append(self.cycle)
            if int(d.tr_exc.value):
                self.exc_cycles.append(self.cycle)
            if int(d.tr_ret.value):
                self.retired += 1
            if int(d.tr_ret2.value):
                self.retired += 1
            if self.cov:
                ev = int(d.cov_ev.value)
                if ev:
                    self.cov.sample_pipe(ev)
            if int(d.tr_irq.value) and self.sb:
                # what retires ahead of it: everything through WB this cycle, plus MEM's
                self.sb.interrupt(self.retired + int(d.tr_mem_v.value) + int(d.tr_mem_v2.value),
                                  int(d.tr_irq_pc.value),
                                  int(d.tr_irq_code.value), self.cycle)
            # WB before MEM: the register write is the older instruction, and a volatile
            # read has to be settled before the ISS steps anything that uses it
            if int(d.tr_rf_we.value):
                self.ap.write(Event("rf", int(d.tr_rf_rd.value), int(d.tr_rf_data.value),
                                    None, self.cycle))
            if int(d.tr_rf_we2.value):
                self.ap.write(Event("rf", int(d.tr_rf_rd2.value), int(d.tr_rf_data2.value),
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
        self.mon = None         # the clock: RetireMonitor.ex_cycles / exc_cycles / hist

    def start(self, image, cov):
        self.iss = RV32I(image)
        mon = self.mon
        if mon is not None:
            self.iss.clock = lambda k: mon.ex_cycles[k] if k < len(mon.ex_cycles) else None
            self.iss.exc_clock = lambda n: mon.exc_cycles[n] if n < len(mon.exc_cycles) else None
            self.iss.hw = mon.hist.get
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

    def _take_irq(self):
        idx, pc, code, cycle = self.irqs.popleft()
        if self.iss.pc != pc:
            self.errors.append(f"cycle {cycle}: core took interrupt {code} at pc {pc:#x}, "
                               f"the ISS is at pc {self.iss.pc:#x} after {idx} instructions")
            self.tohost = -1
            return
        why = self.iss.take_interrupt(code, cycle)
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
        iss = self.iss
        # an instruction may only run if no interrupt was due in its EX cycle
        if iss.clock is not None and self.tohost != -1:
            c = iss.exc_clock(iss.n_exc) if iss.traps_next() else iss.clock(iss.retired)
            if c is not None:
                due = iss.due_irq(c)
                if due is not None:
                    self.errors.append(f"cycle {c}: interrupt {due} was due (mie={iss.mie:#x}), "
                                       f"but pc {iss.pc:#x} ran instead")
                    self.tohost = -1
        unclocked = iss.unclocked
        pc, ins, events = self.iss.step()
        if iss.unclocked != unclocked:
            self.errors.append(f"pc {pc:#x} ({ins:08x}): a clocked read (counter, mip, timer) "
                               f"ran before the core had put the instruction through EX")
            self.tohost = -1
        self.history.append((pc, ins))
        if self.cov and self.iss.last_trap:
            kind, code, vec = self.iss.last_trap
            self.cov.sample_trap(kind, code, vec, pc, ins,
                                 illegal_reason(ins) if code == 2 else None, self.iss.last_mis)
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
        self.sb.mon = self.mon
