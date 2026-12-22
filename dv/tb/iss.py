"""RV32I reference model, the golden side of the scoreboard.

It models the address map the core has: everything outside IO space is the one
4 KiB RAM, aliased, and IO space is the 16-register Wishbone slave the testbench
hangs off the port. Each step returns the architectural events the instruction
causes, in the same form the retire monitor reports them:
    ("rf", rd, value)               a register write, rd != 0
    ("st", addr, rs2_value, funct3) a store, with rs2 before lane alignment
    ("rf", rd, value, "volatile")   a read the ISS can't predict: mcycle/cycle, time, mip,
                                    and loads from the core's timer. The scoreboard takes
                                    the core's value and writes it back with set_reg()

Machine-mode traps (docs/interrupts.md): ecall, ebreak and illegal instructions trap
to mtvec, mret returns, and the CSRs behave as rv32i_csr does. Interrupts are
asynchronous, so the ISS can't know when one arrives: the scoreboard tells it with
take_interrupt() at the instruction the core took it on, and the ISS checks that the
interrupt was enabled there.
"""

MASK32 = 0xFFFFFFFF
RAM_BYTES = 4096
IO_BASE, IO_MASK = 0x10000000, 0xF0000000
IO_REGS = 16
TOHOST = 0xFF8
TIMER_BASE = 0x1F000000         # rv32i_core's default; 64 KiB, never on Wishbone

EXC_ILLEGAL, EXC_EBREAK, EXC_ECALL = 2, 3, 11
IRQ_MSI, IRQ_MTI, IRQ_MEI = 3, 7, 11

CSR_NAMES = {
    0x300: "mstatus", 0x301: "misa", 0x304: "mie", 0x305: "mtvec", 0x310: "mstatush",
    0x340: "mscratch", 0x341: "mepc", 0x342: "mcause", 0x343: "mtval", 0x344: "mip",
    0xB00: "mcycle", 0xB02: "minstret", 0xB80: "mcycleh", 0xB82: "minstreth",
    0xC00: "cycle", 0xC01: "time", 0xC02: "instret", 0xC80: "cycleh", 0xC81: "timeh",
    0xC82: "instreth", 0xF11: "mvendorid", 0xF12: "marchid", 0xF13: "mimpid",
    0xF14: "mhartid", 0xF15: "mconfigptr",
}
VOLATILE_CSRS = {"mcycle", "mcycleh", "cycle", "cycleh", "time", "timeh", "mip"}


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
        if f7 == 0 or (f7 == 0x20 and f3 in (0, 5)):
            return None
        return "funct7"
    if op == 0x0F:
        return None if f3 == 0 else "funct3"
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


class RV32I:
    def __init__(self, image: bytes):
        self.ram = bytearray(RAM_BYTES)
        self.ram[: len(image)] = image[:RAM_BYTES]
        self.io = [0] * IO_REGS
        self.x = [0] * 32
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
        self.last_trap = None                 # (kind, code, vectored) of the last trap taken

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

    def take_interrupt(self, code):
        """The core took interrupt `code` with the next instruction in EX. Returns an
        error string if the ISS says that interrupt was disabled there."""
        why = None
        if not self.mie_bit:
            why = f"interrupt {code} taken with mstatus.MIE = 0"
        elif not (self.mie >> code) & 1:
            why = f"interrupt {code} taken with its mie bit clear (mie={self.mie:#x})"
        self._trap(1, code, 0)
        return why

    def csr_read(self, addr):
        n = CSR_NAMES[addr]
        return {
            "mstatus": (3 << 11) | (self.mpie << 7) | (self.mie_bit << 3),
            "misa": 0x40000100, "mie": self.mie, "mtvec": self.mtvec,
            "mscratch": self.mscratch, "mepc": self.mepc, "mcause": self.mcause,
            "mtval": self.mtval, "minstret": self.minstret & MASK32,
            "minstreth": self.minstret >> 32, "instret": self.minstret & MASK32,
            "instreth": self.minstret >> 32,
        }.get(n, 0)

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

    def _word(self, addr):
        if is_timer(addr):
            return 0                    # volatile: the scoreboard takes the core's value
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
            return                      # the timer isn't modelled, only its reads are taken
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
        if bad is not None or ins in (0x00000073, 0x00100073):
            if bad is not None:
                self._trap(0, EXC_ILLEGAL, ins)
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
            wr = self.load(addr, f3)
            volatile = is_timer(addr)
        elif op == 0x23:                                # stores
            if f3 not in (0, 1, 2):
                raise IllegalInstruction(hex(ins))
            addr = (a + imm_s) & MASK32
            self.store(addr, b, f3)
            events.append(("st", addr, b, f3))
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
        elif op == 0x0F:                                # fence: a nop on this core
            pass
        elif op == 0x73 and f3 == 0:
            if ins == 0x30200073:                       # mret
                next_pc = self.mepc
                self.mie_bit, self.mpie = self.mpie, 1
            # wfi: a nop
        elif op == 0x73:                                # csrrw/s/c(i)
            addr = ins >> 20
            old = self.csr_read(addr)
            src = rs1 if f3 & 4 else a
            writes = (f3 & 3) == 1 or rs1 != 0
            if writes:
                new = {1: src, 2: old | src, 3: old & ~src}[f3 & 3]
                no_count = self.csr_write(addr, new)
            wr = old
            volatile = CSR_NAMES[addr] in VOLATILE_CSRS
        else:
            raise IllegalInstruction(hex(ins))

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
