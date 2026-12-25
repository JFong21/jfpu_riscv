"""Constrained-random RV32I program generator, steered at fcov's bins.

Memory layout (rand.ld):
    0x000..0xBFF  code, plus small never-executed data islands behind a `j`
    0xC00..0xEFF  data window, preloaded with random words, base in x30
    0xF00..0xF7F  literal pool: code and data pointers for the load-as-producer cases
    0xFF8         tohost

Reserved registers (random code reads them, never writes them):
    x27  the data window seen through an aliased address (random high bits, not IO)
    x28  scratch: loop constants and the tohost write
    x29  loop counter
    x30  data window base 0xC00
    x31  IO base 0x1000_0000

Each program draws its own pool of working registers from x1..x26, so over a run every
register gets written and read on both ports, while one program still has few enough
registers that producers and consumers collide. Control flow goes forward except for
bounded loops and short backward hops, so every program terminates.

The menu leans on targeted items as well as plain random ones:
    hazard()      one RAW pair, producer class x consumer class x distance 1..3, with the
                  producer making a value the consumer can use (a data address for a
                  load/store base, a code address for a jalr base)
    corner_*()    loads interesting operand values right before the op that uses them
    branch()      puts loads, stores, branches and writers in the two slots a redirect
                  squashes, and sometimes reads the squashed writer's rd at the target
    far_jump()    runs a stretch of code at an aliased high PC and comes back down
    csr()         a Zicsr instruction on a CSR the program may touch, sometimes with its
                  rs1 produced or its rd consumed right next to it
    illegal()     a word the core must trap on; ecall/ebreak trap too
    mret_to()     mret to a label, with MPIE whatever it is
    timer()       reads mtime, arms mtimecmp a few ticks ahead, or raises msip
    misalign()    a load/store at an address its size doesn't divide (RAM, IO or the timer),
                  or a jal/jalr/branch to a target with bit 1 set: each one must trap

Traps: every program starts with a handler (and, for one in two, a vector table with
mtvec in vectored mode). The handler steps mepc over an exception (a misaligned jump or
branch included: the code after it runs instead), or acknowledges every
interrupt source (the testbench's line at IO register 15, msip, and mtimecmp) for an
interrupt. It saves x28 in mscratch and x29 at 0xF80 and gives both back, so random code
around it never sees it.

mret in random code: an interrupt landing between "csrw mepc" and "mret" would overwrite
mepc, and the mret would then loop back to where it was interrupted. So random code always
writes mepc right before the mret, and also leaves the target at 0xF84. An interrupt can
then only land on the csrw (which runs again) or on the mret itself; for that one the
handler sees an mret at mepc and finishes it, by returning to the target at 0xF84. mie gets a random subset of MSIE/MTIE/MEIE and mstatus.MIE is set
for most programs; the testbench raises the external line at random (test_core.irq_rate).
"""

import os
import random
import subprocess

DATA_BASE, DATA_BYTES = 0xC00, 0x300
LIT_BASE, LIT_WORDS = 0xF00, 32
TEXT_LIMIT = 0xC00

ALU_RR = ["add", "sub", "sll", "slt", "sltu", "xor", "srl", "sra", "or", "and"]
MDU = ["mul", "mulh", "mulhsu", "mulhu", "div", "divu", "rem", "remu"]
ALU_RI = ["addi", "slti", "sltiu", "xori", "ori", "andi"]
SHIFT_I = ["slli", "srli", "srai"]
BRANCH = ["beq", "bne", "blt", "bge", "bltu", "bgeu"]
LOADS = [("lb", 1), ("lh", 2), ("lw", 4), ("lbu", 1), ("lhu", 2)]
STORES = [("sb", 1), ("sh", 2), ("sw", 4)]

INTERESTING = [0, 1, 0xFFFFFFFF, 0x80000000, 0x7FFFFFFF, 2, 0x7FF, 0x800, 0x0000FFFF,
               0xFFFF0000, 0x55555555, 0xAAAAAAAA, 0x80000001, 0xFFFFFFFE, 31, 32, 33]
CORNER = [0, 1, 0xFFFFFFFF, 0x80000000, 0x7FFFFFFF]

PRODUCERS = ["alu", "load", "lui", "auipc", "jal", "jalr", "mdu", "nn"]
CONSUMERS = ["alu_rs1", "alu_rs2", "br_rs1", "br_rs2", "ld_base", "st_base", "st_data",
             "jalr_base", "mdu_rs1", "mdu_rs2", "nn_rs1", "nn_rs2"]
HAZARD_CROSS = [(p, c, d) for p in PRODUCERS for c in CONSUMERS for d in (1, 2, 3)]
# operands that hit the M extension's corners: zero (divide by zero), +-1, INT_MIN (with -1:
# the overflow case), INT_MAX, and the 16-bit split points of the multiplier
MDU_CORNER = [0, 1, 0xFFFFFFFF, 0x80000000, 0x7FFFFFFF, 0xFFFF, 0x10000, 0xFFFF8000, 0x8000,
              7, 0xFFFFFFF9]

# Xjfnn operand corners: every byte -128, every byte 127, mixed, one byte, zero
NN_CORNER = [0x80808080, 0x7F7F7F7F, 0x807F807F, 0x7F80FF01, 0x00000080, 0x01010101, 0,
             0xFFFFFFFF]


def nn_mac(k, rs1, rs2):
    return f".insn r 0x0b, 0, {k}, x0, {rs1}, {rs2}"


def nn_acc(rd, k, rs1):
    return f".insn r 0x0b, 1, {k}, {rd}, {rs1}, x0"


def nn_rq(rd, k, rs1, rs2):
    return f".insn r 0x0b, 2, {k}, {rd}, {rs1}, {rs2}"


RESERVED_READ = ["x27", "x28", "x29", "x30", "x31"]

TIMER = 0x1F000000
# what random csr() may write. CSR_RO is only ever read - mtvec because a random write would
# lose the handler, the rest because they are read-only and a write is illegal. The missing
# ones are illegal whatever the op
CSR_RW = ["mscratch", "mepc", "mcause", "mtval", "mstatus", "mie", "minstret", "minstreth",
          "mcycle", "mcycleh", "mip", "misa", "mstatush"]
CSR_RO = ["mtvec", "cycle", "cycleh", "instret", "instreth", "time", "timeh", "mvendorid",
          "marchid", "mimpid", "mhartid", "mconfigptr"]
CSR_MISSING = [0x302, 0x303, 0x7C0, 0x7B0, 0x320, 0xB03, 0xC03, 0x100, 0xFFF]
# words the core has to call illegal, one family per illegal_reason() kind
ILLEGAL_WORDS = [0x00000000, 0xFFFFFFFF, 0x00004501, 0x0000100F, 0x04000033, 0x0200D013,
                 0x40001013, 0x0000B003, 0x00003023, 0x00002063, 0x00001067, 0x10200073,
                 0x7B200073, 0x00004073, 0x0000300B, 0x0000007F, 0x00200073, 0x40005033,
                 0x06B50533, 0x00106013,
                 0x0000058B, 0x00B0100B, 0x0800200B]     # Xjfnn: nn.mac rd, nn.acc rs2, funct7


# the cached configs (make -C dv CACHE=1): fence.i is legal there, and programs change their own
# code (Gen.smc)
CACHED = os.environ.get("CACHE") == "1"
if CACHED:
    ILLEGAL_WORDS = [w for w in ILLEGAL_WORDS if w != 0x0000100F]


class TextOverflow(Exception):
    pass


class Gen:
    def __init__(self, seed, length=300):
        self.r = random.Random(seed)
        self.seed = seed
        # one program in four is long enough to put code above 0x800, where the
        # instruction memory's top address bit finally toggles
        self.length = length * 2 if self.r.random() < 0.25 else length
        self.lines = []
        self.label = 0
        self.mis_br = 0                     # misalign(): turns so far (the kind: + seed)
        self.mis_ls = 0                     # misalign(): load/store turns so far
        self.lits = []
        cand = [f"x{i}" for i in range(1, 27)]
        self.pool = self.r.sample(cand, self.r.randint(8, 14))
        # aliased data base: low 12 bits are the window, the rest random but never IO
        while True:
            hi = self.r.getrandbits(20)
            if hi >> 16 != 0x1 and hi:
                break
        self.alias = (hi << 12) | DATA_BASE
        self.hz_next = 0

    # helpers --------------------------------------------------------------
    def reg(self, avoid=()):
        c = [p for p in self.pool if p not in avoid]
        return self.r.choice(c)

    def src(self, avoid=()):
        k = self.r.random()
        if k < 0.05:
            return "x0"
        if k < 0.09:
            return self.r.choice(RESERVED_READ)
        return self.reg(avoid)

    def dst(self, avoid=()):
        return "x0" if self.r.random() < 0.03 else self.reg(avoid)

    def imm12(self):
        if self.r.random() < 0.35:
            return self.r.choice([0, 1, -1, 2047, -2048, 0x555, -0x556])
        return self.r.randint(-2048, 2047)

    def new_label(self):
        self.label += 1
        return f"L{self.label}"

    def emit(self, s):
        self.lines.append("    " + s)

    def place(self, lbl):
        self.lines.append(f"{lbl}:")

    def lit(self, expr):
        """A literal pool word; returns its offset from x30."""
        if expr in self.lits:
            i = self.lits.index(expr)
        elif len(self.lits) < LIT_WORDS:
            self.lits.append(expr)
            i = len(self.lits) - 1
        else:
            i = self.r.randrange(2)          # pool full: fall back to a data pointer
        return LIT_BASE - DATA_BASE + 4 * i

    def daddr(self, size=4, misalign=0.06):
        """A data-window offset; now and then not naturally aligned, which traps."""
        off = self.r.randrange(0, DATA_BYTES - 4, size)
        if size > 1 and self.r.random() < misalign:
            off += self.r.randrange(1, 4)
        return off

    def island(self):
        """Two data words behind a jump, never executed. Returns the label."""
        skip, isl = self.new_label(), self.new_label()
        self.emit(f"j {skip}")
        self.place(isl)
        self.emit(f".word {self.r.getrandbits(32):#x}, {self.r.getrandbits(32):#x}")
        self.place(skip)
        return isl

    # items ---------------------------------------------------------------
    def alu(self, rd=None, avoid=()):
        k = self.r.random()
        rd = rd or self.dst(avoid)
        if k < 0.39:
            self.emit(f"{self.r.choice(ALU_RR)} {rd}, {self.src()}, {self.src()}")
        elif k < 0.45:
            self.emit(f"{self.r.choice(MDU)} {rd}, {self.src()}, {self.src()}")
        elif k < 0.8:
            self.emit(f"{self.r.choice(ALU_RI)} {rd}, {self.src()}, {self.imm12()}")
        elif k < 0.9:
            self.emit(f"{self.r.choice(SHIFT_I)} {rd}, {self.src()}, {self.r.choice([0, 1, 31, self.r.randint(0, 31)])}")
        elif k < 0.95:
            self.emit(f"lui {rd}, {self.r.choice([0, 0xFFFFF, 0x80000, self.r.randint(0, 0xFFFFF)])}")
        else:
            self.emit(f"auipc {rd}, {self.r.choice([0, 0xFFFFF, self.r.randint(0, 0xFFFFF)])}")

    def filler(self, avoid):
        """One instruction that writes none of `avoid`."""
        self.emit(f"{self.r.choice(ALU_RR)} {self.dst(avoid)}, {self.src()}, {self.src()}")

    def li(self, rd, v):
        self.emit(f"li {rd}, {v & 0xFFFFFFFF:#x}")

    def load(self, rd=None):
        op, size = self.r.choice(LOADS)
        if rd is None and self.r.random() < 0.1:
            # the base register is also the destination
            r = self.reg()
            self.emit(f"addi {r}, x30, {self.r.randrange(0, 0x100, 4)}")
            self.emit(f"{op} {r}, {self.daddr(size) & 0xFF}({r})")
            return
        base = "x27" if self.r.random() < 0.2 else "x30"
        self.emit(f"{op} {rd or self.dst()}, {self.daddr(size)}({base})")

    def store(self):
        op, size = self.r.choice(STORES)
        base = "x27" if self.r.random() < 0.2 else "x30"
        self.emit(f"{op} {self.src()}, {self.daddr(size)}({base})")

    def neg_off_mem(self):
        # negative and positive immediates around a base inside the window
        t = self.reg()
        mid = DATA_BYTES // 2
        self.emit(f"addi {t}, x30, {mid}")
        off = self.r.randint(-mid + 4, mid - 8)
        if self.r.random() < 0.5:
            op, _ = self.r.choice(LOADS)
            self.emit(f"{op} {self.dst()}, {off}({t})")
        else:
            op, _ = self.r.choice(STORES)
            self.emit(f"{op} {self.src()}, {off}({t})")

    def load_use(self):
        rd = self.reg()
        self.load(rd)
        if self.r.random() < 0.3:
            self.alu(avoid=(rd,))
        self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {rd}, {self.src()}")

    def load_x0(self):
        # a load into x0 must not stall a consumer of x0
        op, size = self.r.choice(LOADS)
        self.emit(f"{op} x0, {self.daddr(size)}(x30)")
        self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, x0, {self.src()}")

    def store_load(self):
        op, size = self.r.choice(STORES)
        off = self.daddr(4, 0)
        self.emit(f"{op} {self.src()}, {off + self.r.randrange(0, 4, size)}(x30)")
        for _ in range(self.r.choice([0, 0, 1, 2])):
            if self.r.random() < 0.3:
                op2, size2 = self.r.choice(STORES)
                self.emit(f"{op2} {self.src()}, {off + self.r.randrange(0, 4, size2)}(x30)")
            else:
                self.alu()
        lop, lsize = self.r.choice(LOADS)
        self.emit(f"{lop} {self.dst()}, {off + self.r.randrange(0, 4, lsize)}(x30)")

    def chain(self):
        r = self.reg()
        self.emit(f"addi {r}, {self.src()}, {self.imm12()}")
        for _ in range(self.r.randint(1, 4)):
            nxt = self.reg()
            self.emit(f"{self.r.choice(ALU_RR)} {nxt}, {r}, {r if self.r.random() < 0.3 else self.src()}")
            r = nxt

    def priority(self):
        # the same reg written at distance 1 and 2 (or 2 and 3): the younger must win
        r = self.reg()
        self.alu(rd=r)
        if self.r.random() < 0.5:
            self.alu(rd=r)
            port = self.r.random() < 0.5
        else:
            self.alu(rd=r)
            self.alu(avoid=(r,))
            port = self.r.random() < 0.5
        o = self.src()
        self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {r if port else o}, {o if port else r}")

    def two_producers(self):
        a, b = self.reg(), None
        b = self.reg(avoid=(a,))
        self.alu(rd=a)
        self.alu(rd=b)
        if self.r.random() < 0.5:
            self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {a}, {b}")
        else:
            self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {b}, {a}")
        r = self.reg()
        self.alu(rd=r)
        self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {r}, {r}")

    def x0_producer(self):
        k = self.r.random()
        if k < 0.25:
            op = self.r.choice(ALU_RI + SHIFT_I)
            imm = self.r.randint(0, 31) if op in SHIFT_I else self.imm12()
            self.emit(f"{op} x0, {self.src()}, {imm}")
        else:
            self.emit(f"{self.r.choice(ALU_RR + MDU[:1])} x0, {self.src()}, {self.src()}")
        if self.r.random() < 0.5:
            self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, x0, {self.src()}")
        else:
            self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {self.src()}, x0")

    def corner_alu(self):
        a, b = self.reg(), None
        b = self.reg(avoid=(a,))
        self.li(a, self.r.choice(CORNER + [self.r.getrandbits(32)]))
        op = self.r.choice(ALU_RR)
        if op in ("sll", "srl", "sra"):
            self.li(b, self.r.choice([0, 1, 31, self.r.randint(2, 30), self.r.randint(32, 0xFFFFFFFF)]))
        else:
            self.li(b, self.r.choice(CORNER + [self.r.getrandbits(32), self.r.getrandbits(32) | 0x80000000]))
        k = self.r.random()
        rs1, rs2 = (a, b) if k < 0.6 else ((a, a) if k < 0.8 else ("x0", b))
        rd = a if self.r.random() < 0.3 else self.dst()
        if self.r.random() < 0.15:
            rs2 = "x0"
        self.emit(f"{op} {rd}, {rs1}, {rs2}")
        if self.r.random() < 0.5:
            op = self.r.choice(ALU_RI + SHIFT_I)
            imm = self.r.choice([0, 1, 31, self.r.randint(2, 30)]) if op in SHIFT_I else self.imm12()
            rs = self.r.choice([a, a, "x0"])
            rd = rs if rs != "x0" and self.r.random() < 0.3 else self.dst()
            self.emit(f"{op} {rd}, {rs}, {imm}")

    def muldiv(self):
        """M instructions on corner operands, then what can sit around one in the pipeline:
        another M instruction that needs its result, a load or MMIO access right ahead (a
        bus wait while it runs), its result into a branch or a store."""
        a = self.reg()
        b = self.reg(avoid=(a,))
        va = self.r.choice(MDU_CORNER + [self.r.getrandbits(32)])
        vb = self.r.choice(MDU_CORNER + [va, self.r.getrandbits(32), self.r.getrandbits(8)])
        self.li(a, va)
        self.li(b, vb)
        k = self.r.random()
        if k < 0.15:                    # an MMIO access right ahead: a bus wait as it starts
            op, size = self.r.choice(LOADS[:3] + STORES)
            off = self.io_off(size)
            if op.startswith("s"):
                self.emit(f"{op} {self.src()}, {off}(x31)")
            else:
                self.emit(f"{op} {self.dst(avoid=(a, b))}, {off}(x31)")
        elif k < 0.3:                   # a load into an operand right ahead (load-use)
            op, size = self.r.choice(LOADS)
            self.emit(f"{op} {b}, {self.daddr(size)}(x30)")
        rs1, rs2 = (a, b) if self.r.random() < 0.8 else self.r.choice([(a, a), ("x0", b), (a, "x0")])
        rd = self.r.choice([a, b, "x0"]) if self.r.random() < 0.3 else self.reg()
        self.emit(f"{self.r.choice(MDU)} {rd}, {rs1}, {rs2}")
        k = self.r.random()
        if rd == "x0":
            return
        if k < 0.3:                     # back-to-back, needing the result
            self.emit(f"{self.r.choice(MDU)} {self.dst()}, {rd}, {self.src()}")
        elif k < 0.45:
            lbl = self.new_label()
            self.emit(f"{self.r.choice(BRANCH)} {rd}, {self.src()}, {lbl}")
            self.alu()
            self.place(lbl)
        elif k < 0.55:
            op, size = self.r.choice(STORES)
            self.emit(f"{op} {rd}, {self.daddr(size)}(x30)")

    def nn(self):
        """Xjfnn: a run of nn.mac on byte corners into the accumulators, then a read (nn.acc or
        nn.rq) right behind or a few behind, and its result used. Around them what the
        pipeline can do: an operand from a load right ahead (load-use), an MMIO access ahead
        (a bus wait), a forward from the instruction just before."""
        k = self.r.randrange(4)
        if self.r.random() < 0.5:                       # start from a known value
            self.emit(nn_acc("x0", k, self.src()))
        a = self.reg()
        b = self.reg(avoid=(a,))
        self.li(a, self.r.choice(NN_CORNER + [self.r.getrandbits(32)]))
        self.li(b, self.r.choice(NN_CORNER + [self.r.getrandbits(32)]))
        for _ in range(self.r.choice([1, 1, 2, 3, 6])):
            j = self.r.random()
            if j < 0.15:                                # load-use into the mac
                op, size = self.r.choice(LOADS)
                self.emit(f"{op} {b}, {self.daddr(size, misalign=0)}(x30)")
            elif j < 0.25:                              # a bus wait ahead
                op, size = self.r.choice(LOADS[:3] + STORES)
                off = self.io_off(size)
                if op.startswith("s"):
                    self.emit(f"{op} {self.src()}, {off}(x31)")
                else:
                    self.emit(f"{op} {self.dst(avoid=(a, b))}, {off}(x31)")
            elif j < 0.4:                               # forwarded operand
                self.emit(f"{self.r.choice(ALU_RR)} {a}, {self.src()}, {self.src()}")
            rs1, rs2 = (a, b) if self.r.random() < 0.85 else self.r.choice([(a, a), ("x0", b), (a, "x0")])
            kk = k if self.r.random() < 0.7 else self.r.randrange(4)
            self.emit(nn_mac(kk, rs1, rs2))
        for _ in range(self.r.choice([0, 0, 0, 1, 2])):
            self.filler((a, b))
        j = self.r.random()
        if j < 0.15:                                    # the read itself waits on a load
            op, size = self.r.choice(LOADS)
            self.emit(f"{op} {b}, {self.daddr(size, misalign=0)}(x30)")
        elif j < 0.25:
            op, size = self.r.choice(LOADS[:3] + STORES)
            self.emit(f"{op} {self.src()}, {self.io_off(size)}(x31)" if op.startswith("s")
                      else f"{op} {self.dst(avoid=(a, b))}, {self.io_off(size)}(x31)")
        rd = self.r.choice([a, b, "x0"]) if self.r.random() < 0.3 else self.reg()
        if self.r.random() < 0.5:
            self.emit(nn_acc(rd, k, self.r.choice([b, "x0", self.src()])))
        else:
            # cfg: random m, every shift now and then 0 or 31, relu, junk in the unused bits
            m = self.r.choice([0, 1, 0xFFFF, self.r.getrandbits(16)])
            sh = self.r.choice([0, 31, self.r.randrange(32)])
            cfg = m | sh << 16 | self.r.getrandbits(1) << 24 | \
                (self.r.getrandbits(32) & 0xFEE00000 if self.r.random() < 0.2 else 0)
            c = self.reg(avoid=(b,))
            self.li(c, cfg)
            self.emit(nn_rq(rd, k, c, self.r.choice([b, "x0", self.src()])))
        if rd == "x0":
            return
        j = self.r.random()
        if j < 0.3:
            self.emit(nn_mac(self.r.randrange(4), rd, self.src()))
        elif j < 0.45:
            lbl = self.new_label()
            self.emit(f"{self.r.choice(BRANCH)} {rd}, {self.src()}, {lbl}")
            self.alu()
            self.place(lbl)
        elif j < 0.55:
            op, size = self.r.choice(STORES)
            self.emit(f"{op} {rd}, {self.daddr(size)}(x30)")

    def corner_branch(self):
        a, b = self.reg(), None
        b = self.reg(avoid=(a,))
        va = self.r.choice(CORNER + [self.r.getrandbits(32)])
        vb = self.r.choice(CORNER + [va, self.r.getrandbits(32)])
        self.li(a, va)
        self.li(b, vb)
        lbl = self.new_label()
        k = self.r.random()
        rs1, rs2 = (a, b) if k < 0.7 else ((a, "x0") if k < 0.85 else ("x0", b))
        self.emit(f"{self.r.choice(BRANCH)} {rs1}, {rs2}, {lbl}")
        self.alu()
        self.place(lbl)

    def slot(self):
        """One instruction for a redirect's shadow. Returns the rd it writes, if any."""
        k = self.r.random()
        if k < 0.06:
            rd = self.reg()
            self.emit(f"{self.r.choice(MDU)} {rd}, {self.src()}, {self.src()}")
            return rd
        if k < 0.3:
            rd = self.reg()
            self.alu(rd=rd)
            return rd
        if k < 0.5:
            op, size = self.r.choice(LOADS)
            rd = self.reg()
            self.emit(f"{op} {rd}, {self.daddr(size)}(x30)")
            return rd
        if k < 0.7:
            op, size = self.r.choice(STORES)
            self.emit(f"{op} {self.src()}, {self.daddr(size)}(x30)")
            return None
        if k < 0.85:
            self.emit(f"{self.r.choice(BRANCH)} {self.src()}, {self.src()}, {self.cur_end}")
            return None
        self.emit(f"jal {self.r.choice(['x0', self.reg()])}, {self.cur_end}")
        return None

    def shadow(self, end):
        self.cur_end = end
        w = self.slot()
        if self.r.random() < 0.85:
            self.slot()
        for _ in range(self.r.randint(0, 2)):
            self.alu()
        return w

    def target_reads(self, w):
        if w and self.r.random() < 0.5:
            self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {w}, {self.src()}")

    def branch(self):
        lbl = self.new_label()
        if self.r.random() < 0.15:
            # load in MEM, the branch in EX, the load's consumer squashed in ID
            r = self.reg()
            self.load(r)
            self.emit(f"{self.r.choice(BRANCH)} {self.src(avoid=(r,))}, {self.src(avoid=(r,))}, {lbl}")
            self.emit(f"add {self.dst()}, {r}, {self.src()}")
            self.place(lbl)
            return
        self.emit(f"{self.r.choice(BRANCH)} {self.src()}, {self.src()}, {lbl}")
        if self.r.random() < 0.08:
            self.place(lbl)           # target is the next instruction
            return
        w = self.shadow(lbl)
        self.place(lbl)
        self.target_reads(w)

    def back_loop(self):
        """Counted loop closed by a backward branch of a random kind."""
        top = self.new_label()
        n = self.r.randint(1, 4)
        kind = self.r.choice(BRANCH)
        self.emit(f"li x29, {n}")
        self.emit("li x28, 1")
        self.place(top)
        for _ in range(self.r.randint(1, 3)):
            self.r.choice([self.alu, self.alu, self.load, self.store])()
        self.emit("addi x29, x29, -1")
        if kind == "bne":
            self.emit(f"bne x29, x0, {top}")
        elif kind == "beq":
            self.emit("sltiu x28, x29, 1")
            self.emit(f"beq x28, x0, {top}")
        elif kind == "blt":
            self.emit(f"blt x0, x29, {top}")
        elif kind == "bge":
            self.emit(f"bge x29, x28, {top}")
        elif kind == "bltu":
            self.emit(f"bltu x0, x29, {top}")
        else:
            self.emit(f"bgeu x29, x28, {top}")

    def io_loop(self):
        """A status-poll-shaped loop: an IO load, then the backward branch right behind it. From
        the second pass the branch is predicted (rv32i_btb), and it sits in EX while the load
        waits on the bus (pipe:bp:held_wait)."""
        top = self.new_label()
        self.emit(f"li x29, {self.r.randint(2, 4)}")
        self.place(top)
        op, size = self.r.choice(LOADS)
        self.emit(f"{op} {self.reg(avoid=('x31',))}, {self.r.randrange(0, 64, 4)}(x31)")
        self.emit("addi x29, x29, -1")
        self.emit(f"bne x29, x0, {top}")

    def back_jump(self):
        a, b, c = self.new_label(), self.new_label(), self.new_label()
        self.emit(f"j {b}")
        self.place(a)
        self.alu()
        self.emit(f"j {c}")
        self.place(b)
        if self.r.random() < 0.5:
            self.emit(f"jal {self.dst()}, {a}")
        else:
            t = self.reg()
            self.emit(f"la {t}, {a}")
            self.emit(f"jalr {self.dst()}, 0({t})")
        self.alu()
        self.place(c)

    def jal(self):
        lbl = self.new_label()
        self.emit(f"jal {self.r.choice(['x0', 'x1', self.reg()])}, {lbl}")
        w = self.shadow(lbl)
        self.place(lbl)
        self.target_reads(w)

    def jalr(self):
        lbl = self.new_label()
        t = self.reg()
        k = self.r.random()
        if k < 0.2:
            self.emit(f"la {t}, {lbl}+1")            # odd target: bit 0 is dropped
            imm = 0
        elif k < 0.25:
            self.emit(f"la {t}, {lbl}+{self.r.choice([2, 3])}")   # bit 1 set: traps
            imm = 0
        elif k < 0.5:
            self.emit(f"la {t}, {lbl}+8")
            imm = -8
        elif k < 0.7:
            self.emit(f"la {t}, {lbl}-12")
            imm = 12
        else:
            self.emit(f"la {t}, {lbl}")
            imm = 0
        rd = t if self.r.random() < 0.25 else self.r.choice(["x0", self.reg()])
        self.emit(f"jalr {rd}, {imm}({t})")
        w = self.shadow(lbl)
        self.place(lbl)
        self.target_reads(w)

    def double_redirect(self):
        # a jump whose target is a taken branch: two redirects back to back
        a, b = self.new_label(), self.new_label()
        self.emit(f"jal x0, {a}")
        self.alu()
        self.place(a)
        self.emit(f"beq x0, x0, {b}")
        self.alu()
        self.place(b)

    def far_jump(self):
        """Run a stretch at an aliased high PC: same RAM, every PC bit toggles."""
        up, down = self.new_label(), self.new_label()
        hi = self.r.choice([0xFFFFF, 0x80000, 0x7FFFF, 0x55555, 0xAAAAA, self.r.getrandbits(20)])
        t = self.reg()
        self.emit(f"lw {t}, {self.lit(f'{up} + {hi << 12:#x}')}(x30)")
        self.emit(f"jalr {self.r.choice(['x0', self.reg()])}, 0({t})")
        self.alu()
        self.place(up)
        for _ in range(self.r.randint(2, 6)):
            self.r.choice([self.alu, self.branch, self.load, self.store, self.jalr])()
        t = self.reg()
        self.emit(f"lw {t}, {self.lit(down)}(x30)")
        self.emit(f"jalr x0, 0({t})")
        self.alu()
        self.place(down)

    def io_off(self, size):
        off = self.r.randrange(0, 64, size)
        if size > 1 and self.r.random() < 0.12:
            off = (off & ~3) | self.r.randrange(1, 4)     # not naturally aligned: traps
        return off

    def mmio(self):
        k = self.r.random()
        base = "x31"
        if k < 0.1:
            # IO space but past the 16 registers: reads 0, writes vanish, on both sides.
            # never the timer's 64 KiB at 0x1F00_0000, which timer() covers
            t = self.reg()
            hi = self.r.getrandbits(24)
            while (hi >> 12) == 0xF00:
                hi = self.r.getrandbits(24)
            self.li(t, 0x10000000 | (hi << 4))
            base = t
        if self.r.random() < 0.5:
            op, size = self.r.choice(STORES)
            off = self.io_off(size)
            self.emit(f"{op} {self.src()}, {off}({base})")
            if self.r.random() < 0.5:
                lop, lsize = self.r.choice(LOADS)
                self.emit(f"{lop} {self.dst(avoid=(base,))}, {off & ~3 | self.r.randrange(0, 4, lsize)}({base})")
        else:
            op, size = self.r.choice(LOADS)
            r = self.reg(avoid=(base,))    # a load into the base would move the next access
            self.emit(f"{op} {r}, {self.io_off(size)}({base})")
            if self.r.random() < 0.5:
                if self.r.random() < 0.5:
                    self.alu(avoid=(r, base))
                self.emit(f"{self.r.choice(ALU_RR)} {self.dst(avoid=(base,))}, {r}, {self.src()}")
            elif self.r.random() < 0.5:
                op, size = self.r.choice(LOADS + STORES)
                if (op, size) in STORES:
                    self.emit(f"{op} {self.src()}, {self.io_off(size)}({base})")
                else:
                    self.emit(f"{op} {self.dst(avoid=(base,))}, {self.io_off(size)}({base})")
            if self.r.random() < 0.3:
                # two stores back to back on the bus
                op, size = self.r.choice(STORES)
                self.emit(f"{op} {self.src()}, {self.io_off(size)}({base})")
                op, size = self.r.choice(STORES)
                self.emit(f"{op} {self.src()}, {self.io_off(size)}({base})")

    def bus_mix(self):
        """A Wishbone access right next to a RAM or timer access, so a bus wait freezes the
        pipeline with the other one in MEM (a RAM store, a timer read or write) or in WB (a
        RAM or timer load whose data has to be held). Also a CSR write in EX behind the bus
        access: mcycle and mtime are the two whose writes aren't idempotent, so a write
        repeated while frozen would show."""
        t = self.reg()
        k = self.r.random()
        other = self.r.choice(["ram_ld", "ram_st", "tmr_ld", "tmr_st", "mtime", "mcycle"])
        if other == "mtime":
            self.emit(f"li {t}, {TIMER + 0xBFF8:#x}")
            acc = f"sw {self.r.choice(['x0', 'x30'])}, 0({t})"
        elif other == "mcycle":
            acc = f"csrw {self.r.choice(['mcycle', 'mcycleh'])}, {self.r.choice(['x0', 'x30', t])}"
            self.emit(f"li {t}, {self.r.getrandbits(12)}")
        elif other.startswith("tmr"):
            off = self.r.choice([0xBFF8, 0xBFFC, 0x4000, 0x4004, 0])
            self.emit(f"li {t}, {TIMER + off:#x}")
            if other == "tmr_ld":
                rd = self.reg(avoid=(t,))
                acc = f"lw {rd}, 0({t})"
            elif off == 0x4004:
                acc = f"sw x31, 0({t})"                  # mtimecmp high: far out
            elif off == 0x4000:
                acc = f"sw x30, 0({t})"                  # low word with the high far out
            elif off == 0:
                acc = f"sw x0, 0({t})"                   # msip off
            else:
                acc = f"lw {self.dst(avoid=(t,))}, 0({t})"
        elif other == "ram_ld":
            op, size = self.r.choice(LOADS)
            acc = f"{op} {self.dst(avoid=(t,))}, {self.daddr(size, 0)}(x30)"
        else:
            op, size = self.r.choice(STORES)
            acc = f"{op} {self.src()}, {self.daddr(size, 0)}(x30)"
        if self.r.random() < 0.5:
            io = f"lw {self.dst(avoid=(t,))}, {self.r.randrange(0, 56, 4)}(x31)"
        elif other == "tmr_ld":
            io = f"sw {self.src(avoid=(rd,))}, {self.r.randrange(0, 56, 4)}(x31)"   # no load-use bubble
        else:
            io = f"sw {self.src()}, {self.r.randrange(0, 56, 4)}(x31)"
        if other == "tmr_ld" and k < 0.8:
            self.emit(acc)                    # the timer load in WB while the IO access waits
            self.emit(io)
        elif k < 0.5 or other == "mcycle":
            self.emit(io)
            if other == "mcycle" and self.r.random() < 0.5:
                self.alu(avoid=(t,))          # the write two behind: in EX while WB waits
            self.emit(acc)
        else:
            self.emit(acc)
            self.emit(io)
        if other in ("mtime", "mcycle"):
            self.emit(f"csrr {self.dst(avoid=(t,))}, {'time' if other == 'mtime' else 'mcycle'}")

    def misalign(self):
        """Something that takes a misaligned exception; the handler skips it."""
        k = self.r.random()
        if k < 0.45:
            # a load or store at a bad offset, in RAM (base sometimes produced right before
            # it, so the faulting address comes through a forward), IO, or the timer
            # op x place take turns (from a seed-dependent start), so each of the 15
            # misalign:<op>:io / :timer / RAM bins comes up by construction, not by luck
            kinds = [(x, w) for x in LOADS + STORES if x[1] > 1 for w in range(3)]
            (op, size), where = kinds[(self.mis_ls + 2 * self.seed) % len(kinds)]
            self.mis_ls += 1
            bad = self.r.choice([1, 3] if size == 2 else [1, 2, 3])
            if where == 0:
                t = self.reg()
                self.emit(f"addi {t}, x30, {self.r.randrange(0, DATA_BYTES - 8, 4)}")
                if self.r.random() < 0.4:
                    self.alu(avoid=(t,))
                base, off = t, bad
            elif where == 1:
                base, off = "x31", self.r.randrange(0, 64, 4) + bad
            else:
                # a misaligned write to mtimecmp low = 0 would fire the timer at once
                t = self.reg()
                self.emit(f"li {t}, {TIMER + self.r.choice([0x4000, 0xBFF8, 0]):#x}")
                base, off = t, bad
            if op in ("sh", "sw"):
                self.emit(f"{op} {self.r.choice(['x0', self.src(avoid=(base,))])}, {off}({base})")
            else:
                self.emit(f"{op} {self.dst()}, {off}({base})")
            return
        lbl = self.new_label()
        d = self.r.choice([2, -2, 6])
        if k < 0.6:
            self.emit(f"jal {self.r.choice(['x0', 'x1', self.reg()])}, {lbl}{d:+d}")
        elif k < 0.75:
            t = self.reg()
            self.emit(f"la {t}, {lbl}")
            self.emit(f"jalr {self.r.choice(['x0', self.reg()])}, {self.r.choice([2, 3, -2, 6])}({t})")
        else:
            # taken or not, on random or forwarded operands; only a taken one traps. The kinds
            # take turns, and each kind's first turn in a program (and every other one after
            # it) is surely taken, so its taken bin (misalign:<op>_taken) doesn't rest on luck
            turn = self.mis_br
            op = BRANCH[(turn + self.seed) % len(BRANCH)]
            self.mis_br += 1
            if (turn // len(BRANCH)) % 2 == 0:
                if self.r.random() < 0.5:
                    taken = {"beq": "x0, x0", "bge": "x0, x0", "bgeu": "x0, x0",
                             "bne": "x31, x0", "blt": "x0, x31", "bltu": "x0, x31"}[op]
                    self.emit(f"{op} {taken}, {lbl}{d:+d}")
                else:
                    # the same, with the first operand made right before (forwarded)
                    a = self.reg()
                    v, other = {"beq": (0, "x0"), "bge": (0, "x0"), "bgeu": (0, "x0"),
                                "bne": (1, "x0"), "blt": (-1, "x0"), "bltu": (0, "x31")}[op]
                    self.emit(f"addi {a}, x0, {v}")
                    self.emit(f"{op} {a}, {other}, {lbl}{d:+d}")
            elif self.r.random() < 0.5:
                a = self.reg()
                self.alu(rd=a)
                self.emit(f"{op} {a}, {self.src()}, {lbl}{d:+d}")
            else:
                self.emit(f"{op} {self.src()}, {self.src()}, {lbl}{d:+d}")
        # the shadow runs after the trap; the label (and the words around it) never are
        # reached by the bad jump itself, so they are just more code
        self.alu()
        self.alu()
        self.place(lbl)
        self.alu()
        self.alu()

    def system(self):
        self.emit(self.r.choice(["fence", "ecall", "ebreak", "fence rw, rw", "wfi"]))

    # traps and CSRs ------------------------------------------------------
    def csr(self):
        k = self.r.random()
        if k < 0.75:
            name = self.r.choice(CSR_RW)
        elif k < 0.92:
            name = self.r.choice(CSR_RO)            # a read, or an illegal write
        else:
            name = f"{self.r.choice(CSR_MISSING):#x}"   # illegal whatever the op
        op = self.r.choice(["csrrw", "csrrs", "csrrc", "csrrwi", "csrrsi", "csrrci"])
        if name == "mtvec" or (name in CSR_RO and self.r.random() < 0.7):
            # mtvec is writable, but a random write would lose the handler: only read it
            op = self.r.choice(["csrrs", "csrrc", "csrrsi", "csrrci"])   # mostly a plain read
            src = "x0" if not op.endswith("i") else "0"
        elif op.endswith("i"):
            src = str(self.r.choice([0, 0, 1, 8, 31, self.r.randrange(32)]))
        else:
            src = self.src()
            if self.r.random() < 0.3:
                # produce rs1 right before it: an ALU result or a load
                src = self.reg()
                if self.r.random() < 0.5:
                    self.emit(f"addi {src}, {self.src()}, {self.imm12()}")
                else:
                    self.emit(f"lw {src}, {self.daddr()}(x30)")
                for _ in range(self.r.choice([0, 0, 1, 2])):
                    self.alu(avoid=(src,))
        rd = "x0" if self.r.random() < 0.15 else self.dst()    # csrw/csrs/csrc/csrwi...
        self.emit(f"{op} {rd}, {name}, {src}")
        if rd != "x0" and self.r.random() < 0.4:
            for _ in range(self.r.choice([0, 1, 2])):
                self.alu(avoid=(rd,))
            c = self.r.choice(["alu_rs1", "alu_rs2", "br", "st"])
            if c == "alu_rs1":
                self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {rd}, {self.src()}")
            elif c == "alu_rs2":
                self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {self.src()}, {rd}")
            elif c == "br":
                lbl = self.new_label()
                self.emit(f"{self.r.choice(BRANCH)} {rd}, {self.src()}, {lbl}")
                self.alu()
                self.place(lbl)
            else:
                self.emit(f"sw {rd}, {self.daddr()}(x30)")

    def illegal(self):
        w = self.r.choice(ILLEGAL_WORDS)
        if self.r.random() < 0.2:
            # a missing CSR, as a raw word, any op
            w = (self.r.choice(CSR_MISSING) << 20) | (self.r.randrange(32) << 15) | \
                (self.r.choice([1, 2, 3, 5, 6, 7]) << 12) | (self.r.randrange(32) << 7) | 0x73
        self.emit(f".word {w:#010x}")

    def smc(self):
        """CACHE=1 only: self-modifying code. Store a new instruction over one further on, then
        fence.i, then run it: the store sits in the data cache (dirty, with write-back) and the
        old word may be in the instruction cache, so fence.i must clean one and invalidate the
        other. Sometimes a few instructions go between the fence.i and the new one, sometimes
        the store and the fence.i are apart; an interrupt may land anywhere in between."""
        slot = self.new_label()
        t = self.reg()
        v = self.reg(avoid=(t,))
        rd, rs = self.reg(), self.reg()
        imm = self.r.randrange(-2048, 2048)
        new = ((imm & 0xFFF) << 20) | (int(rs[1:]) << 15) | (int(rd[1:]) << 7) | 0x13  # addi
        self.emit(f"la {t}, {slot}")
        self.li(v, new)
        self.emit(f"sw {v}, 0({t})")
        for _ in range(self.r.choice([0, 0, 1, 3])):
            self.alu()
        self.emit("fence.i")
        for _ in range(self.r.choice([0, 0, 1, 2])):
            self.alu()
        self.place(slot)
        self.emit(f"xori {self.reg()}, {self.reg()}, 0x5a5")   # what was there before

    def mret_to(self):
        lbl = self.new_label()
        t = self.reg()
        self.emit(f"la {t}, {lbl}")
        self.emit(f"sw {t}, -124(x0)")
        if self.r.random() < 0.3:
            self.emit("csrsi mstatus, 0")            # just a read
        self.emit(f"csrw mepc, {t}")
        self.emit("mret")
        self.alu()                                   # skipped
        self.place(lbl)

    def irq_poke(self):
        """Raise interrupts from the program itself, so they land on a chosen instruction:
        a store to IO register 14 is taken at the end of MEM and the line is high the next
        cycle, which is when the instruction two behind the store is in EX."""
        t, u = self.reg(), None
        v = self.r.random()
        self.emit(f"li {t}, 0x888")
        self.emit(f"csrw mie, {t}")
        self.emit(f"li {t}, 1")
        if v < 0.35:
            # the interrupt meets an mret, an ecall/ebreak/illegal word, or a taken branch in EX
            lbl = self.new_label()
            u = self.reg(avoid=(t,))
            self.emit(f"la {u}, {lbl}")
            self.emit(f"sw {u}, -124(x0)")
            self.emit("csrsi mstatus, 8")
            self.emit(f"sw {t}, 56(x31)")
            k = self.r.choice(["mret", "ecall", "ebreak", "illegal", "branch"])
            if k == "mret":
                self.emit(f"csrw mepc, {u}")         # right before the mret, see the top
            else:
                self.alu(avoid=(t,))
            if k == "illegal":
                self.emit(f".word {self.r.choice(ILLEGAL_WORDS):#010x}")
            elif k == "branch":
                self.emit(f"beq x0, x0, {lbl}")
            else:
                self.emit(k)
            self.alu()
            self.place(lbl)
        elif v < 0.7:
            # several sources pending at once, then enabled together: priority decides
            self.emit("csrci mstatus, 8")
            k = self.r.random()
            if k < 0.5:
                self.emit(f"sw {t}, 56(x31)")               # external
            u = self.reg(avoid=(t,))
            self.emit(f"li {u}, {TIMER:#x}")
            self.emit(f"sw {t}, 0({u})")                     # msip
            if k >= 0.25:
                self.emit(f"li {u}, {TIMER + 0x4000:#x}")
                self.emit(f"sw x0, 4({u})")
                self.emit(f"sw x0, 0({u})")                  # mtimecmp = 0: due now
            self.alu(avoid=(t, u))
            self.emit(f"csrr {self.reg(avoid=(t, u))}, mip")   # all of them show, none taken
            self.emit("csrsi mstatus, 8")
        else:
            # pending while disabled, then mret turns MIE back on: taken on the first
            # instruction back
            lbl = self.new_label()
            u = self.reg(avoid=(t,))
            self.emit("csrci mstatus, 8")
            self.emit(f"sw {t}, 56(x31)")
            self.emit(f"li {u}, 0x80")
            self.emit(f"csrs mstatus, {u}")                 # MPIE
            self.emit(f"la {u}, {lbl}")
            self.emit(f"sw {u}, -124(x0)")
            self.emit(f"csrw mepc, {u}")
            self.emit("mret")
            self.alu()
            self.place(lbl)
        self.alu()

    def timer(self):
        k = self.r.random()
        t = self.reg()
        self.emit(f"li {t}, {TIMER:#x}")
        if k < 0.3:
            off = self.r.choice([0xBFF8, 0xBFFC, 0x4000, 0x4004, 0, 0x8])   # 0x8: reads 0
            self.emit(f"li {t}, {TIMER + off:#x}")
            self.emit(f"lw {self.dst()}, 0({t})")
        elif k < 0.75:
            # arm the timer a few ticks out; the handler disarms it again. The usual three
            # writes: high word out of reach, low word, high word (mtime's is always 0 here)
            u = self.reg(avoid=(t,))
            self.emit(f"li {u}, {TIMER + 0x4000:#x}")
            v = self.reg(avoid=(t, u))
            self.emit(f"li {v}, -1")
            self.emit(f"sw {v}, 4({u})")
            self.emit(f"li {v}, {TIMER + 0xBFF8:#x}")
            self.emit(f"lw {v}, 0({v})")
            self.emit(f"addi {v}, {v}, {self.r.randint(1, 60)}")
            self.emit(f"sw {v}, 0({u})")
            self.emit(f"sw x0, 4({u})")
        elif k < 0.8:
            self.emit(f"sw {self.r.choice(['x0', 'x30', self.reg()])}, 0({t})")   # msip = bit 0
        elif k < 0.85:
            # a byte or half of ones into mtimecmp's high word: only ever further out
            u = self.reg(avoid=(t,))
            self.emit(f"li {t}, {TIMER + 0x4000:#x}")
            self.emit(f"li {u}, -1")
            if self.r.random() < 0.5:
                self.emit(f"sb {u}, {4 + self.r.randrange(4)}({t})")
            else:
                self.emit(f"sh {u}, {4 + 2 * self.r.randrange(2)}({t})")
        else:
            # mtime itself is writable: put it back near zero (mtimecmp is far out or due)
            self.emit(f"li {t}, {TIMER + 0xBFF8:#x}")
            # the high word only ever to 0: near 2^64 it would pass the handler's "far future"
            if self.r.random() < 0.5:
                self.emit(f"sw x0, 4({t})")
            else:
                self.emit(f"sw {self.r.choice(['x0', self.reg(avoid=(t,))])}, 0({t})")

    # the RAW cross -------------------------------------------------------------
    def hazard(self, p=None, c=None, d=None):
        if p is None and c is None and d is None:
            # walk the producer x consumer x distance cross in order, from a different place
            # in each program, so every one of its 288 cells comes up across a regression
            # rather than by luck
            k = (self.seed * 35 + self.hz_next) % len(HAZARD_CROSS)
            self.hz_next += 1
            p, c, d = HAZARD_CROSS[k]
        p = p or self.r.choice(PRODUCERS)
        c = c or self.r.choice(CONSUMERS)
        d = d or self.r.choice([1, 2, 3])
        r = self.reg()
        need = {"ld_base": "data", "st_base": "data", "jalr_base": "code"}.get(c, "any")
        tgt = self.new_label() if need == "code" else None
        isl = None
        if need == "data" and p in ("auipc", "jal", "jalr"):
            isl = self.island()

        # producer
        ref = None              # label r points at, for auipc/jal/jalr
        data_off = None         # consumer immediate, for data bases
        if p == "nn":
            # an accumulator set to the value, then read back: nn.acc r, k, x0
            k = self.r.randrange(4)
            if need == "data":
                base = self.r.choice(["x30", "x27"])
                self.emit(nn_acc("x0", k, base))
                data_off = self.r.randrange(0, DATA_BYTES - 4)
            elif need == "code":
                self.emit(f"la {r}, {tgt}")
                self.emit(nn_acc("x0", k, r))
            else:
                self.emit(nn_acc("x0", k, self.src(avoid=(r,))))
                if self.r.random() < 0.3:
                    self.emit(nn_mac(k, self.src(avoid=(r,)), self.src(avoid=(r,))))
            if need == "any" and self.r.random() < 0.4:
                cfg = self.reg(avoid=(r,))
                self.li(cfg, self.r.getrandbits(25))
                self.emit(nn_rq(r, k, cfg, self.src(avoid=(r,))))
            else:
                self.emit(nn_acc(r, k, "x0"))
        elif p == "mdu":
            # the M result is the address: base * 1, base / 1 or base | (0 * x)
            if need == "data":
                base = self.r.choice(["x30", "x27"])
                self.emit(f"addi {r}, x0, 1")
                self.emit(f"{self.r.choice(['mul', 'div', 'divu'])} {r}, {base}, {r}")
                data_off = self.r.randrange(0, DATA_BYTES - 4)
            elif need == "code":
                t = self.reg(avoid=(r,))
                self.emit(f"addi {t}, x0, 1")
                self.emit(f"la {r}, {tgt}")
                self.emit(f"{self.r.choice(['mul', 'divu'])} {r}, {r}, {t}")
            else:
                self.emit(f"{self.r.choice(MDU)} {r}, {self.src(avoid=(r,))}, {self.src(avoid=(r,))}")
        elif p == "alu":
            if need == "data":
                base = self.r.choice(["x30", "x27"])
                k = self.r.randrange(0, DATA_BYTES - 0x100, 4)
                self.emit(f"addi {r}, {base}, {k}")
                data_off = self.r.randrange(0, 0xFC)
            elif need == "code":
                self.emit(f"lui {r}, %hi({tgt})")
                self.emit(f"addi {r}, {r}, %lo({tgt})")
            else:
                self.alu(rd=r)
        elif p == "load":
            if need == "data":
                self.emit(f"lw {r}, {self.lit(f'{self.r.choice([DATA_BASE, self.alias]):#x}')}(x30)")
                data_off = self.r.randrange(0, DATA_BYTES - 4)
            elif need == "code":
                self.emit(f"lw {r}, {self.lit(tgt)}(x30)")
            else:
                op, size = self.r.choice(LOADS)
                self.emit(f"{op} {r}, {self.daddr(size)}(x30)")
        elif p == "lui":
            if need == "data":
                # word aligned, or a halfword/word consumer would take a misaligned trap
                # instead of completing the pair
                a = (self.alias & ~0xFFF) | (DATA_BASE + self.r.randrange(0, DATA_BYTES - 4, 4))
                self.emit(f"lui {r}, %hi({a:#x})")
                data_off = f"%lo({a:#x})"
            elif need == "code":
                self.emit(f"lui {r}, %hi({tgt})")
            else:
                self.emit(f"lui {r}, {self.r.randint(0, 0xFFFFF)}")
        elif p == "auipc":
            ref = self.new_label()
            self.place(ref)
            self.emit(f"auipc {r}, {0 if need != 'any' else self.r.randint(0, 0xFFFFF)}")
        elif p == "jal":
            ref = self.new_label()
            self.emit(f"jal {r}, {ref}")
            self.place(ref)
        elif p == "jalr":
            ref = self.new_label()
            t = self.reg(avoid=(r,))
            self.emit(f"la {t}, {ref}")
            self.emit(f"jalr {r}, 0({t})")
            self.place(ref)
        # label differences can't go in an immediate (GAS sizes branches late), so the
        # offsets are counted out here: the island is 2 words behind a 1-word jump, and
        # `la` is auipc + addi
        back = {"auipc": 8, "jal": 12, "jalr": 20}.get(p)
        if p in ("auipc", "jal", "jalr") and need == "data":
            data_off = -back + self.r.randrange(0, 5)

        for _ in range(d - 1):
            self.filler((r,))

        # consumer
        o = self.src(avoid=(r,))
        if c == "alu_rs1":
            if self.r.random() < 0.5:
                self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {r}, {o}")
            else:
                self.emit(f"{self.r.choice(ALU_RI)} {self.dst()}, {r}, {self.imm12()}")
        elif c == "alu_rs2":
            self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {o}, {r}")
        elif c == "mdu_rs1":
            self.emit(f"{self.r.choice(MDU)} {self.dst()}, {r}, {o}")
        elif c == "mdu_rs2":
            self.emit(f"{self.r.choice(MDU)} {self.dst()}, {o}, {r}")
        elif c == "nn_rs1":
            k = self.r.randrange(4)
            self.emit(self.r.choice([nn_mac(k, r, o), nn_acc(self.dst(), k, r), nn_rq(self.dst(), k, r, o)]))
        elif c == "nn_rs2":
            k = self.r.randrange(4)
            self.emit(self.r.choice([nn_mac(k, o, r), nn_rq(self.dst(), k, o, r)]))
        elif c in ("br_rs1", "br_rs2"):
            lbl = self.new_label()
            a, b = (r, o) if c == "br_rs1" else (o, r)
            self.emit(f"{self.r.choice(BRANCH)} {a}, {b}, {lbl}")
            self.alu()
            self.place(lbl)
        elif c == "st_data":
            op, size = self.r.choice(STORES)
            self.emit(f"{op} {r}, {self.daddr(size)}(x30)")
        elif c in ("ld_base", "st_base"):
            op, size = self.r.choice(LOADS if c == "ld_base" else STORES)
            if isinstance(data_off, int):
                data_off = min(data_off, 2047)
                if p in ("alu", "load", "mdu", "nn"):
                    # the base is word aligned here: keep the access aligned too, so the pair
                    # isn't lost to a misaligned trap (misalign() covers those)
                    data_off &= ~(size - 1)
            if c == "ld_base":
                self.emit(f"{op} {self.dst()}, {data_off}({r})")
            else:
                self.emit(f"{op} {self.src()}, {data_off}({r})")
        elif c == "jalr_base":
            if p in ("auipc", "jal", "jalr"):
                # ref -> [auipc] fillers jalr nop tgt
                imm = 4 * (d + 1) + (4 if p == "auipc" else 0)
            elif p == "lui":
                imm = f"%lo({tgt})"
            else:
                imm = "0"
            self.emit(f"jalr {self.r.choice(['x0', self.reg(avoid=(r,))])}, {imm}({r})")
            self.emit(f"addi {self.reg()}, {self.src()}, 1")      # skipped
            self.place(tgt)

    def trap_setup(self):
        start, vec, trap = "Lstart", "Lvec", "Ltrap"
        self.emit(f"j {start}")
        vectored = self.r.random() < 0.5
        if vectored:
            self.lines.append(".balign 4")
            self.place(vec)
            for _ in range(12):
                self.emit(f"j {trap}")
        self.place(trap)
        self.emit("csrw mscratch, x28")
        self.emit("sw x29, -128(x0)")               # 0xF80 through the RAM alias
        self.emit("csrr x28, mcause")
        self.emit("bltz x28, 1f")
        self.emit("csrr x28, mepc")                 # exception: step over the instruction
        self.emit("addi x28, x28, 4")
        self.emit("csrw mepc, x28")
        self.emit("j 2f")
        self.lines.append("1:")
        self.emit("csrr x28, mepc")                 # interrupt: on an mret?
        self.emit("lw x29, 0(x28)")
        self.emit("li x28, 0x30200073")
        self.emit("bne x29, x28, 3f")
        self.emit("lw x28, -124(x0)")               # yes: go where it was going (0xF84)
        self.emit("csrw mepc, x28")
        self.lines.append("3:")
        self.emit("lui x28, 0x10000")               # ack every source
        self.emit("sw x0, 60(x28)")                 # the testbench's line (IO reg 15)
        self.emit(f"li x28, {TIMER:#x}")
        self.emit("sw x0, 0(x28)")                  # msip
        self.emit("li x29, -1")
        self.emit(f"li x28, {TIMER + 0x4000:#x}")
        self.emit("sw x29, 4(x28)")                 # mtimecmp = far future
        self.lines.append("2:")
        self.emit("lw x29, -128(x0)")
        self.emit("csrr x28, mscratch")
        self.emit("mret")
        self.place(start)
        self.emit(f"la x28, {vec if vectored else trap}")
        if vectored:
            self.emit("ori x28, x28, 1")
        self.emit("csrw mtvec, x28")
        # every mscratch bit both ways, whatever values the random code happens to write
        self.emit("li x28, -1")
        self.emit("csrw mscratch, x28")
        self.emit("csrw mscratch, x0")
        self.emit(f"li x28, {self.r.choice([0, 0x8, 0x80, 0x800, 0x808, 0x880, 0x888, 0x888]):#x}")
        self.emit("csrw mie, x28")
        if self.r.random() < 0.8:
            self.emit("csrsi mstatus, 8")

    # program -------------------------------------------------------------
    def build(self):
        self.lines = [f"# random program, seed {self.seed}", ".option norelax", ".text",
                      ".globl _start", "_start:"]
        self.lits = [f"{DATA_BASE:#x}", f"{self.alias:#x}"]
        self.trap_setup()
        self.emit(f"li x30, {DATA_BASE:#x}")
        self.emit("li x31, 0x10000000")
        self.emit(f"li x27, {self.alias:#x}")
        for r in self.pool:
            v = self.r.choice(INTERESTING) if self.r.random() < 0.4 else self.r.getrandbits(32)
            self.li(r, v)
        menu = [(self.alu, 22), (self.chain, 6), (self.load, 5), (self.store, 5),
                (self.load_use, 6), (self.load_x0, 1), (self.store_load, 4),
                (self.neg_off_mem, 2), (self.branch, 9), (self.corner_branch, 4),
                (self.corner_alu, 10), (self.back_loop, 3), (self.io_loop, 1), (self.back_jump, 2),
                (self.jal, 3), (self.jalr, 3), (self.double_redirect, 1), (self.far_jump, 1),
                (self.mmio, 5), (self.system, 1), (self.hazard, 18), (self.priority, 3),
                (self.two_producers, 2), (self.x0_producer, 1),
                (self.csr, 6), (self.illegal, 1), (self.mret_to, 1), (self.timer, 1),
                (self.irq_poke, 1), (self.misalign, 2), (self.bus_mix, 2), (self.muldiv, 5),
                (self.nn, 5)]
        if CACHED:
            menu.append((self.smc, 3))
        items, weights = zip(*menu)
        while len(self.lines) < self.length:
            self.r.choices(items, weights)[0]()
        # no handler running when the testbench compares the final registers
        self.emit("csrci mstatus, 8")
        self.emit("li x28, 1")
        self.emit("li x29, 0xff8")
        self.emit("sw x28, 0(x29)")
        self.lines.append("1:  j 1b")
        # data window, preloaded so loads see both signs in every lane
        self.lines.append('.section .dwin, "aw"')
        words = [self.r.choice([self.r.getrandbits(32), 0x80808080, 0x7F7F7F7F, 0xFFFF8000,
                                0x00008000, 0xFFFFFFFF]) for _ in range(DATA_BYTES // 4)]
        for i in range(0, len(words), 8):
            self.lines.append("    .word " + ", ".join(f"{w:#x}" for w in words[i:i + 8]))
        self.lines.append('.section .lit, "aw"')
        for e in self.lits:
            self.lines.append(f"    .word {e}")
        return "\n".join(self.lines) + "\n"


def assemble(src, workdir, name, prefix="riscv64-unknown-elf-"):
    here = os.path.dirname(os.path.abspath(__file__))
    s = os.path.join(workdir, name + ".S")
    elf = os.path.join(workdir, name + ".elf")
    binf = os.path.join(workdir, name + ".bin")
    with open(s, "w") as f:
        f.write(src)
    p = subprocess.run([prefix + "gcc", "-march=rv32im_zicsr_zifencei", "-mabi=ilp32", "-nostdlib",
                        "-nostartfiles", "-Wl,--no-warn-rwx-segments",
                        "-T", os.path.join(here, "rand.ld"), s, "-o", elf],
                       capture_output=True, text=True)
    if p.returncode:
        if "runs into the data window" in p.stderr:
            raise TextOverflow(name)
        raise RuntimeError(f"assembling {s} failed:\n{p.stderr}")
    subprocess.run([prefix + "objcopy", "-O", "binary", elf, binf], check=True)
    with open(binf, "rb") as f:
        return f.read()


def build_image(seed, length, workdir):
    """Generate and assemble one program, shortening it if the code outgrows its region."""
    name = f"rand_{seed}"
    while True:
        try:
            return assemble(Gen(seed, length).build(), workdir, name)
        except TextOverflow:
            length = int(length * 0.8)


if __name__ == "__main__":
    import sys
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    print(Gen(seed).build())
