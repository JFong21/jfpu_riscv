"""RV32I reference model, the golden side of the scoreboard.

It models the address map the core has: everything outside IO space is the one
4 KiB RAM, aliased, and IO space is the 16-register Wishbone slave the testbench
hangs off the port. Each step returns the architectural events the instruction
causes, in the same form the retire monitor reports them:
    ("rf", rd, value)               a register write, rd != 0
    ("st", addr, rs2_value, funct3) a store, with rs2 before lane alignment
"""

MASK32 = 0xFFFFFFFF
RAM_BYTES = 4096
IO_BASE, IO_MASK = 0x10000000, 0xF0000000
IO_REGS = 16
TOHOST = 0xFF8


def sext(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


class IllegalInstruction(Exception):
    pass


class RV32I:
    def __init__(self, image: bytes):
        self.ram = bytearray(RAM_BYTES)
        self.ram[: len(image)] = image[:RAM_BYTES]
        self.io = [0] * IO_REGS
        self.x = [0] * 32
        self.pc = 0
        self.instret = 0

    # memory -------------------------------------------------------------
    @staticmethod
    def is_io(addr):
        return (addr & IO_MASK) == IO_BASE

    def _word(self, addr):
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
        events = []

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
            wr = self.load((a + imm_i) & MASK32, f3)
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
        elif op in (0x0F, 0x73):                        # fence / system: no-ops here
            pass
        else:
            raise IllegalInstruction(hex(ins))

        if wr is not None and rd != 0:
            wr &= MASK32
            self.x[rd] = wr
            events.append(("rf", rd, wr))
        self.pc = next_pc
        self.instret += 1
        return pc, ins, events
