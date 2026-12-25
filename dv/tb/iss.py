"""RV32I reference model, the golden side of the scoreboard.

It models the address map the core has: everything outside IO space is the one
4 KiB RAM, aliased, and IO space is the 16-register Wishbone slave the testbench
hangs off the port. Each step returns the architectural events the instruction
causes, in the same form the retire monitor reports them:
    ("rf", rd, value)               a register write, rd != 0
    ("st", addr, rs2_value, funct3) a store, with rs2 before lane alignment
    ("rf", rd, value, "volatile")   a read the ISS couldn't predict because it has no clock
                                    (see below); the scoreboard reports it as an error

Some reads depend on *when* an instruction runs: mcycle/cycle, time, mip, and loads from
the core's timer. The testbench gives the ISS a clock: `clock(k)` is the cycle the k-th
retired instruction was in EX, `exc_clock(n)` the cycle the n-th exception was taken, and
`hw(c)` what the timer model (env.TimerModel) and the external line held in cycle c, and
whether the pipeline was frozen by a bus wait then. With them those reads are exact: mcycle
counts cycles from reset and from the last write, mtime and mip come from the timer model, a
timer load reads it in MEM (the first cycle after EX that isn't frozen).

Xjfnn (rv32i_nnu, docs/nn_extension.md) is in too: nn() below, with the four accumulators as
model state. nn.mac writes no register, so it shows up only through a later nn.acc or nn.rq.

The M extension (rv32i_mdu) is in: mdu() below. An M instruction takes several cycles in EX,
which the clock above already accounts for, since it is the RTL's own EX cycles.

Machine-mode traps (docs/interrupts.md): ecall, ebreak, illegal instructions, misaligned
loads and stores, and jumps or taken branches to a target with bit 1 set trap to mtvec, mret returns, and the CSRs behave as rv32i_csr does. Interrupts are
asynchronous, so the ISS can't know when one arrives: the scoreboard tells it with
take_interrupt() at the instruction the core took it on. With the clock, the ISS checks
that it was the highest-priority interrupt due in that cycle (pending in the model, enabled
in mie and mstatus), and due_irq() says whether one was due when an instruction ran instead.
"""

MASK32 = 0xFFFFFFFF
RAM_BYTES = 4096
# the cached dv configs (make -C dv CACHE=1) build fence.i; it is a nop here, since this
# memory is fetched from directly
FENCEI = (__import__("os").environ.get("CACHE") or "0") == "1"
IO_BASE, IO_MASK = 0x10000000, 0xF0000000
IO_REGS = 16
TOHOST = 0xFF8
TIMER_BASE = 0x1F000000         # rv32i_core's default; 64 KiB, never on Wishbone

EXC_ILLEGAL, EXC_EBREAK, EXC_ECALL = 2, 3, 11
EXC_IMISALIGN, EXC_LMISALIGN, EXC_SMISALIGN = 0, 4, 6
IRQ_MSI, IRQ_MTI, IRQ_MEI = 3, 7, 11

CSR_NAMES = {
    0x300: "mstatus", 0x301: "misa", 0x304: "mie", 0x305: "mtvec", 0x310: "mstatush",
    0x340: "mscratch", 0x341: "mepc", 0x342: "mcause", 0x343: "mtval", 0x344: "mip",
    0xB00: "mcycle", 0xB02: "minstret", 0xB80: "mcycleh", 0xB82: "minstreth",
    0xC00: "cycle", 0xC01: "time", 0xC02: "instret", 0xC80: "cycleh", 0xC81: "timeh",
    0xC82: "instreth", 0xF11: "mvendorid", 0xF12: "marchid", 0xF13: "mimpid",
    0xF14: "mhartid", 0xF15: "mconfigptr",
}
CLOCKED_CSRS = {"mcycle", "mcycleh", "cycle", "cycleh", "time", "timeh", "mip"}
IRQ_PRIORITY = (IRQ_MEI, IRQ_MSI, IRQ_MTI)        # the spec's order: external, software, timer


class NoClock(Exception):
    """A clocked read with no cycle to read it at: the ISS ran ahead of the core."""


def sext(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


class IllegalInstruction(Exception):
    pass


def is_timer(addr):
    return (addr >> 16) == (TIMER_BASE >> 16)


def illegal_reason(ins):
    """None if the core runs this word, else why it is illegal (for coverage)."""
    op, f3, f7 = ins & 0x7F, (ins >> 12) & 7, ins >> 25
    if ins & 3 != 3:
        return "compressed" if ins & 0xFFFF else "zero"
    if op in (0x37, 0x17, 0x6F):
        return None
    if op == 0x67:
        return None if f3 == 0 else "funct3"
    if op == 0x63:
        return None if f3 not in (2, 3) else "funct3"
    if op == 0x03:
        return None if f3 in (0, 1, 2, 4, 5) else "funct3"
    if op == 0x23:
        return None if f3 in (0, 1, 2) else "funct3"
    if op == 0x13:
        if f3 == 1 and f7 != 0:
            return "funct7"
        if f3 == 5 and f7 not in (0, 0x20):
            return "funct7"
        return None
    if op == 0x33:
        if f7 in (0, 1) or (f7 == 0x20 and f3 in (0, 5)):      # f7 = 1: the M extension
            return None
        return "funct7"
    if op == 0x0B:                  # Xjfnn: funct7 00000aa; nn.mac rd = 0, nn.acc rs2 = 0
        if f7 >> 2:
            return "funct7"
        if f3 == 0:
            return None if (ins >> 7) & 31 == 0 else "nn_rd"
        if f3 == 1:
            return None if (ins >> 20) & 31 == 0 else "nn_rs2"
        return None if f3 == 2 else "funct3"
    if op == 0x0F:                  # fence; fence.i only on a core with caches (CACHE=1)
        return None if f3 == 0 or (f3 == 1 and FENCEI) else "funct3"
    if op == 0x73:
        if f3 == 0:
            return None if ins in (0x00000073, 0x00100073, 0x30200073, 0x10500073) else "system"
        if f3 == 4:
            return "funct3"
        addr, rs1 = ins >> 20, (ins >> 15) & 31
        if addr not in CSR_NAMES:
            return "csr_addr"
        writes = (f3 & 3) == 1 or rs1 != 0
        if addr >> 10 == 3 and writes:
            return "csr_ro_write"
        return None
    return "opcode"


def dot4(a, b):
    """nn.mac's sum: four signed byte products"""
    return sum(sext(a >> 8 * i, 8) * sext(b >> 8 * i, 8) for i in range(4))


def requant(acc, cfg):
    """nn.rq: the accelerator's requant (ml/intmodel.py). cfg = m[15:0], s[20:16], relu[24]"""
    m, s, relu = cfg & 0xFFFF, (cfg >> 16) & 31, (cfg >> 24) & 1
    p = sext(acc, 32) * m
    if s:
        p = (p + (1 << (s - 1))) >> s
    return max(0 if relu else -128, min(127, p)) & MASK32


def mdu(f3, a, b):
    """mul/mulh/mulhsu/mulhu/div/divu/rem/remu (funct3 0..7), straight from the spec's table:
    no trap on divide by zero (quotient all ones, remainder the dividend) or on overflow
    (INT_MIN / -1 = INT_MIN, remainder 0). Python's // floors, so the signed ones go through
    magnitudes and truncate toward zero."""
    sa, sb = sext(a, 32), sext(b, 32)
    if f3 == 0:
        return (a * b) & MASK32
    if f3 == 1:
        return ((sa * sb) >> 32) & MASK32
    if f3 == 2:
        return ((sa * b) >> 32) & MASK32
    if f3 == 3:
        return (a * b) >> 32
    if f3 in (5, 7):
        if b == 0:
            return MASK32 if f3 == 5 else a
        return a // b if f3 == 5 else a % b
    if b == 0:
        return MASK32 if f3 == 4 else a
    q = abs(sa) // abs(sb)
    if (sa < 0) != (sb < 0):
        q = -q
    return (q if f3 == 4 else sa - q * sb) & MASK32      # INT_MIN / -1 wraps to INT_MIN


class RV32I:
    def __init__(self, image: bytes):
        self.ram = bytearray(RAM_BYTES)
        self.ram[: len(image)] = image[:RAM_BYTES]
        self.io = [0] * IO_REGS
        self.x = [0] * 32
        self.nn_acc = [0] * 4                 # Xjfnn's accumulators (rv32i_nnu)
        self.pc = 0
        self.instret = 0        # steps, trapped ones included
        self.retired = 0        # what the core counts: instructions that leave EX, not trapped
        # CSRs, as rv32i_csr keeps them
        self.mie_bit = self.mpie = 0          # mstatus.MIE / MPIE
        self.mie = 0                          # bits 3, 7, 11
        self.mtvec = 0                        # BASE | MODE bit 0
        self.mscratch = self.mepc = self.mtval = 0
        self.mcause = 0                       # bit 31 + 4-bit code
        self.minstret = 0
        self.mcycle_base = (0, 0)             # (value, free-running count when it held it)
        self.n_exc = 0                        # exceptions taken so far
        self.unclocked = 0                    # clocked reads made with no clock (an error)
        self.last_trap = None                 # (kind, code, vectored) of the last trap taken
        self.last_mis = None                  # (cause, mtval, kind) of the last step, if misaligned
        # the testbench's clock (see the top); None: clocked reads come back volatile
        self.clock = self.exc_clock = self.hw = None

    def _hw_at(self, c):
        st = self.hw(c) if (self.hw and c is not None) else None
        if st is None:
            raise NoClock(f"no timer state for cycle {c}")
        return st

    def ex_cycle(self):
        """The cycle the instruction being stepped was in EX (it retires)."""
        c = self.clock(self.retired) if self.clock else None
        if c is None:
            raise NoClock(f"no EX cycle for retired instruction {self.retired}")
        return c

    @staticmethod
    def mip_of(st):
        return (st["ext"] << IRQ_MEI) | (st["mtip"] << IRQ_MTI) | (st["msip"] << IRQ_MSI)

    def due_irq(self, c):
        """The interrupt the core must take in cycle c with the CSRs as they are, or None."""
        if not self.mie_bit:
            return None
        hw = self._hw_at(c)
        if hw and hw.get("dstep"):
            return None             # a debugger single-step (dcsr.step, stepie = 0)
        due = self.mie & self.mip_of(hw)
        for code in IRQ_PRIORITY:
            if due >> code & 1:
                return code
        return None

    def set_reg(self, rd, v):
        if rd:
            self.x[rd] = v & MASK32

    # traps ----------------------------------------------------------------
    def _trap(self, irq, code, tval):
        self.mepc = self.pc & ~3
        self.mcause = (irq << 31) | code
        self.mtval = tval & MASK32
        self.mpie, self.mie_bit = self.mie_bit, 0
        vec = irq and (self.mtvec & 1)
        base = self.mtvec & ~3
        self.pc = (base + 4 * code) & MASK32 if vec else base
        self.last_trap = ("irq" if irq else "exc", code, bool(self.mtvec & 1))

    def irq_enabled(self, code):
        return bool(self.mie_bit and (self.mie >> code) & 1)

    def take_interrupt(self, code, cycle=None):
        """The core took interrupt `code` in cycle `cycle`, with the next instruction in EX.
        Returns an error string if that wasn't the interrupt due there."""
        why = None
        if not self.mie_bit:
            why = f"interrupt {code} taken with mstatus.MIE = 0"
        elif not (self.mie >> code) & 1:
            why = f"interrupt {code} taken with its mie bit clear (mie={self.mie:#x})"
        elif cycle is not None and self.hw:
            try:
                want = self.due_irq(cycle)
                if want != code:
                    mip = self.mip_of(self._hw_at(cycle))
                    why = (f"interrupt {code} taken, but the one due is {want} "
                           f"(mip={mip:#x}, mie={self.mie:#x})")
            except NoClock as e:
                why = str(e)
        self._trap(1, code, 0)
        return why

    # clocked reads --------------------------------------------------------
    def mcycle_at(self, c):
        val, free0 = self.mcycle_base
        return (val + self._hw_at(c)["free"] - free0) & ((1 << 64) - 1)

    def timer_word(self, addr, c):
        st = self._hw_at(c)
        off = (addr - TIMER_BASE) & 0xFFFC
        return {0x0000: st["msip"], 0x4000: st["mtimecmp"] & MASK32,
                0x4004: st["mtimecmp"] >> 32, 0xBFF8: st["mtime"] & MASK32,
                0xBFFC: st["mtime"] >> 32}.get(off, 0)

    def csr_read(self, addr):
        n = CSR_NAMES[addr]
        return {
            "mstatus": (3 << 11) | (self.mpie << 7) | (self.mie_bit << 3),
            "misa": 0x40801100, "mie": self.mie, "mtvec": self.mtvec,
            "mscratch": self.mscratch, "mepc": self.mepc, "mcause": self.mcause,
            "mtval": self.mtval, "minstret": self.minstret & MASK32,
            "minstreth": self.minstret >> 32, "instret": self.minstret & MASK32,
            "instreth": self.minstret >> 32,
        }.get(n, 0) if n not in CLOCKED_CSRS else self._clocked_csr(n)

    def _clocked_csr(self, n):
        c = self.ex_cycle()
        if n in ("mcycle", "cycle"):
            return self.mcycle_at(c) & MASK32
        if n in ("mcycleh", "cycleh"):
            return self.mcycle_at(c) >> 32
        st = self._hw_at(c)
        if n == "time":
            return st["mtime"] & MASK32
        if n == "timeh":
            return st["mtime"] >> 32
        return self.mip_of(st)                          # mip

    def csr_write(self, addr, v):
        """Returns True when the write replaced minstret, which then doesn't count this one."""
        n = CSR_NAMES[addr]
        v &= MASK32
        if n == "mstatus":
            self.mie_bit, self.mpie = (v >> 3) & 1, (v >> 7) & 1
        elif n == "mie":
            self.mie = v & 0x888
        elif n == "mtvec":
            self.mtvec = v & ~2                     # MODE 2/3 reserved: bit 0 only
        elif n == "mscratch":
            self.mscratch = v
        elif n == "mepc":
            self.mepc = v & ~3
        elif n == "mcause":
            self.mcause = v & 0x8000000F
        elif n == "mtval":
            self.mtval = v
        elif n in ("mcycle", "mcycleh"):
            c = self.ex_cycle()
            old = self.mcycle_at(c)
            new = (old & ~MASK32) | v if n == "mcycle" else (old & MASK32) | (v << 32)
            # the write replaces this cycle's increment: the next cycle holds it
            self.mcycle_base = (new, self._hw_at(c)["free"] + 1)
        elif n == "minstret":
            self.minstret = (self.minstret & ~MASK32) | v
            return True
        elif n == "minstreth":
            self.minstret = (self.minstret & MASK32) | (v << 32)
            return True
        return False

    # memory -------------------------------------------------------------
    @staticmethod
    def is_io(addr):
        return (addr & IO_MASK) == IO_BASE

    def mem_cycle(self):
        """The cycle the instruction being stepped finished MEM: the first one after EX in
        which the pipeline wasn't frozen."""
        c = self.ex_cycle() + 1
        while self._hw_at(c).get("stall"):
            c += 1
        return c

    def _word(self, addr):
        if is_timer(addr):
            return self.timer_word(addr, self.mem_cycle())
        if self.is_io(addr):
            idx = ((addr - IO_BASE) & MASK32) >> 2
            return self.io[idx] if idx < IO_REGS else 0
        a = addr & (RAM_BYTES - 1) & ~3
        return int.from_bytes(self.ram[a : a + 4], "little")

    def load(self, addr, funct3):
        word = self._word(addr)
        off = addr & 3
        if funct3 in (0, 4):
            v = (word >> (8 * off)) & 0xFF
            return sext(v, 8) & MASK32 if funct3 == 0 else v
        if funct3 in (1, 5):
            v = (word >> (8 * (off & 2))) & 0xFFFF
            return sext(v, 16) & MASK32 if funct3 == 1 else v
        return word

    def store(self, addr, value, funct3):
        size = {0: 1, 1: 2, 2: 4}[funct3 & 3]
        off = addr & 3 & ~(size - 1)
        lanes = ((1 << size) - 1) << off
        data = (value << (8 * off)) & MASK32
        if is_timer(addr):
            return                      # the testbench's timer model sees the core's stores
        if self.is_io(addr):
            idx = ((addr - IO_BASE) & MASK32) >> 2
            if idx < IO_REGS:
                old = self.io[idx]
                for i in range(4):
                    if lanes >> i & 1:
                        old = (old & ~(0xFF << 8 * i)) | (data & (0xFF << 8 * i))
                self.io[idx] = old
            return
        a = addr & (RAM_BYTES - 1) & ~3
        for i in range(4):
            if lanes >> i & 1:
                self.ram[a + i] = (data >> (8 * i)) & 0xFF

    def peek(self, addr):
        a = addr & (RAM_BYTES - 1) & ~3
        return int.from_bytes(self.ram[a : a + 4], "little")

    def fetch(self):
        return self.peek(self.pc)

    # execute ------------------------------------------------------------
    def misaligned(self, ins=None):
        """(cause, mtval, kind) if `ins` (default: the next instruction) takes a misaligned
        exception with the registers as they are now, else None. kind names it for coverage:
        the mnemonic, or "<branch>_taken"."""
        if ins is None:
            ins = self.fetch()
        if illegal_reason(ins) is not None:
            return None
        op, f3 = ins & 0x7F, (ins >> 12) & 7
        a, b = self.x[(ins >> 15) & 0x1F], self.x[(ins >> 20) & 0x1F]
        pc = self.pc
        if op in (0x03, 0x23):
            imm = sext(ins >> 20, 12) if op == 0x03 else \
                sext(((ins >> 25) << 5) | ((ins >> 7) & 0x1F), 12)
            addr = (a + imm) & MASK32
            size = {0: 1, 1: 2, 2: 4, 4: 1, 5: 2}[f3]
            if addr & (size - 1):
                name = {0x03: {1: "lh", 2: "lw", 5: "lhu"}, 0x23: {1: "sh", 2: "sw"}}[op][f3]
                return (EXC_LMISALIGN if op == 0x03 else EXC_SMISALIGN, addr, name)
            return None
        if op == 0x6F:
            imm = sext(((ins >> 31) << 20) | (((ins >> 12) & 0xFF) << 12)
                       | (((ins >> 20) & 1) << 11) | (((ins >> 21) & 0x3FF) << 1), 21)
            t = (pc + imm) & MASK32
            return (EXC_IMISALIGN, t, "jal") if t & 2 else None
        if op == 0x67:
            t = (a + sext(ins >> 20, 12)) & MASK32 & ~1
            return (EXC_IMISALIGN, t, "jalr") if t & 2 else None
        if op == 0x63:
            imm = sext(((ins >> 31) << 12) | (((ins >> 7) & 1) << 11)
                       | (((ins >> 25) & 0x3F) << 5) | (((ins >> 8) & 0xF) << 1), 13)
            t = (pc + imm) & MASK32
            sa, sb = sext(a, 32), sext(b, 32)
            taken = {0: a == b, 1: a != b, 4: sa < sb, 5: sa >= sb, 6: a < b, 7: a >= b}[f3]
            if taken and t & 2:
                name = {0: "beq", 1: "bne", 4: "blt", 5: "bge", 6: "bltu", 7: "bgeu"}[f3]
                return (EXC_IMISALIGN, t, name + "_taken")
        return None

    def traps_next(self):
        """The next instruction takes an exception (not an interrupt) when it runs."""
        ins = self.fetch()
        return (illegal_reason(ins) is not None or ins in (0x00000073, 0x00100073)
                or self.misaligned(ins) is not None)

    def step(self):
        ins = self.fetch()
        op = ins & 0x7F
        rd = (ins >> 7) & 0x1F
        f3 = (ins >> 12) & 7
        rs1 = (ins >> 15) & 0x1F
        rs2 = (ins >> 20) & 0x1F
        f7 = ins >> 25
        a, b = self.x[rs1], self.x[rs2]
        imm_i = sext(ins >> 20, 12)
        imm_s = sext(((ins >> 25) << 5) | ((ins >> 7) & 0x1F), 12)
        imm_b = sext(((ins >> 31) << 12) | (((ins >> 7) & 1) << 11)
                     | (((ins >> 25) & 0x3F) << 5) | (((ins >> 8) & 0xF) << 1), 13)
        imm_u = ins & 0xFFFFF000
        imm_j = sext(((ins >> 31) << 20) | (((ins >> 12) & 0xFF) << 12)
                     | (((ins >> 20) & 1) << 11) | (((ins >> 21) & 0x3FF) << 1), 21)

        pc, next_pc = self.pc, (self.pc + 4) & MASK32
        wr = None
        volatile = False
        events = []
        self.last_trap = None
        no_count = False

        bad = illegal_reason(ins)
        self.last_mis = mis = self.misaligned(ins)
        if bad is not None or ins in (0x00000073, 0x00100073) or mis is not None:
            self.n_exc += 1
            if mis is not None:
                self._trap(0, mis[0], mis[1])
            elif bad is not None:
                # mtval: the instruction's own bits, 16 of them for a 16-bit-length encoding
                self._trap(0, EXC_ILLEGAL, ins if ins & 3 == 3 else ins & 0xFFFF)
            elif ins == 0x00100073:
                self._trap(0, EXC_EBREAK, pc)
            else:
                self._trap(0, EXC_ECALL, 0)
            self.instret += 1
            return pc, ins, events

        if op == 0x37:                                  # lui
            wr = imm_u
        elif op == 0x17:                                # auipc
            wr = (pc + imm_u) & MASK32
        elif op == 0x6F:                                # jal
            wr, next_pc = pc + 4, (pc + imm_j) & MASK32
        elif op == 0x67:                                # jalr
            wr, next_pc = pc + 4, (a + imm_i) & MASK32 & ~1
        elif op == 0x63:                                # branches
            sa, sb = sext(a, 32), sext(b, 32)
            taken = {0: a == b, 1: a != b, 4: sa < sb, 5: sa >= sb,
                     6: a < b, 7: a >= b}.get(f3)
            if taken is None:
                raise IllegalInstruction(hex(ins))
            if taken:
                next_pc = (pc + imm_b) & MASK32
        elif op == 0x03:                                # loads
            if f3 not in (0, 1, 2, 4, 5):
                raise IllegalInstruction(hex(ins))
            addr = (a + imm_i) & MASK32
            try:
                wr = self.load(addr, f3)
            except NoClock:
                wr, volatile = 0, True
        elif op == 0x23:                                # stores
            if f3 not in (0, 1, 2):
                raise IllegalInstruction(hex(ins))
            addr = (a + imm_s) & MASK32
            self.store(addr, b, f3)
            events.append(("st", addr, b, f3))
        elif op == 0x0B:                                # Xjfnn
            k = f7 & 3
            if f3 == 0:
                self.nn_acc[k] = (self.nn_acc[k] + dot4(a, b)) & MASK32
            else:
                wr = self.nn_acc[k] if f3 == 1 else requant(self.nn_acc[k], a)
                self.nn_acc[k] = a if f3 == 1 else b
        elif op == 0x33 and f7 == 1:                    # M extension
            wr = mdu(f3, a, b)
        elif op in (0x13, 0x33):                        # alu
            rr = op == 0x33
            y = b if rr else imm_i & MASK32
            sh = y & 0x1F
            alt = f7 == 0x20
            if f3 == 0:
                wr = a - y if (rr and alt) else a + y
            elif f3 == 1:
                wr = a << sh
            elif f3 == 2:
                wr = int(sext(a, 32) < sext(y, 32))
            elif f3 == 3:
                wr = int(a < (y & MASK32))
            elif f3 == 4:
                wr = a ^ y
            elif f3 == 5:
                wr = (sext(a, 32) >> sh) if alt else (a >> sh)
            elif f3 == 6:
                wr = a | y
            else:
                wr = a & y
        elif op == 0x0F:                                # fence, fence.i: nops here
            pass
        elif op == 0x73 and f3 == 0:
            if ins == 0x30200073:                       # mret
                next_pc = self.mepc
                self.mie_bit, self.mpie = self.mpie, 1
            # wfi: a nop
        elif op == 0x73:                                # csrrw/s/c(i)
            addr = ins >> 20
            try:
                old = self.csr_read(addr)
            except NoClock:
                old, volatile = 0, True
            src = rs1 if f3 & 4 else a
            writes = (f3 & 3) == 1 or rs1 != 0
            if writes and not volatile:
                new = {1: src, 2: old | src, 3: old & ~src}[f3 & 3]
                try:
                    no_count = self.csr_write(addr, new)
                except NoClock:
                    volatile = True
            wr = old
        else:
            raise IllegalInstruction(hex(ins))

        if volatile:
            self.unclocked += 1
        if wr is not None and rd != 0:
            wr &= MASK32
            self.x[rd] = wr
            events.append(("rf", rd, wr, "volatile") if volatile else ("rf", rd, wr))
        self.pc = next_pc
        self.instret += 1
        self.retired += 1
        if not no_count:
            self.minstret = (self.minstret + 1) & ((1 << 64) - 1)
        return pc, ins, events
