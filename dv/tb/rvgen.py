"""Constrained-random RV32I program generator.

The register pool is kept small (x1..x12) so producers and consumers collide a lot,
which is where a forwarding/stall bug would show up. Control flow only goes
forward, apart from bounded counted loops, so every program terminates. The end
stores 1 to tohost.

Reserved registers:
    x28  scratch for the tohost write
    x29  loop counter
    x30  data window base 0x800, never written by random code
    x31  IO base 0x1000_0000
"""

import os
import random
import subprocess
import tempfile

POOL = [f"x{i}" for i in range(1, 13)]
DATA_BASE, DATA_BYTES = 0x800, 0x400

ALU_RR = ["add", "sub", "sll", "slt", "sltu", "xor", "srl", "sra", "or", "and"]
ALU_RI = ["addi", "slti", "sltiu", "xori", "ori", "andi"]
SHIFT_I = ["slli", "srli", "srai"]
BRANCH = ["beq", "bne", "blt", "bge", "bltu", "bgeu"]
LOADS = [("lb", 1), ("lh", 2), ("lw", 4), ("lbu", 1), ("lhu", 2)]
STORES = [("sb", 1), ("sh", 2), ("sw", 4)]

INTERESTING = [0, 1, 2, 0x7FF, 0x800, 0xFFFFFFFF, 0x80000000, 0x7FFFFFFF,
               0x0000FFFF, 0xFFFF0000, 0x55555555, 0xAAAAAAAA]


class Gen:
    def __init__(self, seed, length=200):
        self.r = random.Random(seed)
        self.seed = seed
        self.length = length
        self.lines = []
        self.label = 0

    # helpers --------------------------------------------------------------
    def reg(self):
        return self.r.choice(POOL)

    def src(self):
        # bias toward x0 now and then, and toward recently written registers
        if self.r.random() < 0.05:
            return "x0"
        return self.reg()

    def dst(self):
        return "x0" if self.r.random() < 0.03 else self.reg()

    def imm12(self):
        if self.r.random() < 0.3:
            return self.r.choice([0, 1, -1, 2047, -2048, 0x555, -0x556])
        return self.r.randint(-2048, 2047)

    def new_label(self):
        self.label += 1
        return f"L{self.label}"

    def emit(self, s):
        self.lines.append("    " + s)

    # items ---------------------------------------------------------------
    def alu(self):
        k = self.r.random()
        if k < 0.45:
            self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {self.src()}, {self.src()}")
        elif k < 0.8:
            self.emit(f"{self.r.choice(ALU_RI)} {self.dst()}, {self.src()}, {self.imm12()}")
        elif k < 0.9:
            self.emit(f"{self.r.choice(SHIFT_I)} {self.dst()}, {self.src()}, {self.r.randint(0, 31)}")
        elif k < 0.95:
            self.emit(f"lui {self.dst()}, {self.r.randint(0, 0xFFFFF)}")
        else:
            self.emit(f"auipc {self.dst()}, {self.r.randint(0, 0xFFFFF)}")

    def mem_off(self, size):
        return self.r.randrange(0, DATA_BYTES, size)

    def load(self, rd=None):
        op, size = self.r.choice(LOADS)
        self.emit(f"{op} {rd or self.dst()}, {self.mem_off(size)}(x30)")

    def store(self):
        op, size = self.r.choice(STORES)
        self.emit(f"{op} {self.src()}, {self.mem_off(size)}(x30)")

    def load_use(self):
        rd = self.reg()
        self.load(rd)
        # consumer straight after the load, maybe one later: exercises the bubble
        if self.r.random() < 0.3:
            self.alu()
        self.emit(f"{self.r.choice(ALU_RR)} {self.dst()}, {rd}, {self.src()}")

    def store_load(self):
        op, size = self.r.choice(STORES)
        off = self.mem_off(4)
        self.emit(f"{op} {self.src()}, {off}(x30)")
        lop = self.r.choice([l for l in LOADS if l[1] <= size] or LOADS)
        self.emit(f"{lop[0]} {self.dst()}, {off}(x30)")

    def chain(self):
        # back-to-back dependent ops: distance 1, 2, 3 forwarding
        r = self.reg()
        self.emit(f"addi {r}, {self.src()}, {self.imm12()}")
        for _ in range(self.r.randint(1, 4)):
            nxt = self.reg()
            self.emit(f"{self.r.choice(ALU_RR)} {nxt}, {r}, {r if self.r.random() < 0.3 else self.src()}")
            r = nxt

    def branch(self):
        lbl = self.new_label()
        self.emit(f"{self.r.choice(BRANCH)} {self.src()}, {self.src()}, {lbl}")
        for _ in range(self.r.randint(0, 3)):
            self.alu()
        self.lines.append(f"{lbl}:")

    def jal(self):
        lbl = self.new_label()
        self.emit(f"jal {self.dst()}, {lbl}")
        for _ in range(self.r.randint(0, 3)):
            self.alu()
        self.lines.append(f"{lbl}:")

    def jalr(self):
        lbl = self.new_label()
        t = self.reg()
        self.emit(f"la {t}, {lbl}")
        rd = self.dst()
        self.emit(f"jalr {rd}, 0({t})")
        for _ in range(self.r.randint(0, 2)):
            self.alu()
        self.lines.append(f"{lbl}:")

    def loop(self):
        lbl = self.new_label()
        self.emit(f"li x29, {self.r.randint(1, 4)}")
        self.lines.append(f"{lbl}:")
        for _ in range(self.r.randint(1, 3)):
            self.r.choice([self.alu, self.alu, self.load, self.store])()
        self.emit("addi x29, x29, -1")
        self.emit(f"bnez x29, {lbl}")

    def mmio(self):
        off = self.r.randrange(0, 64, 4)
        if self.r.random() < 0.5:
            self.emit(f"sw {self.src()}, {off}(x31)")
        else:
            self.emit(f"lw {self.dst()}, {off}(x31)")

    # program -------------------------------------------------------------
    def build(self):
        self.lines = [f"# random program, seed {self.seed}", ".text", ".globl _start", "_start:"]
        self.emit(f"li x30, {DATA_BASE}")
        self.emit("li x31, 0x10000000")
        for r in POOL:
            v = self.r.choice(INTERESTING) if self.r.random() < 0.4 else self.r.getrandbits(32)
            self.emit(f"li {r}, {v}")
        menu = [(self.alu, 30), (self.chain, 10), (self.load, 6), (self.store, 6),
                (self.load_use, 8), (self.store_load, 5), (self.branch, 12),
                (self.jal, 3), (self.jalr, 3), (self.loop, 4), (self.mmio, 3)]
        items, weights = zip(*menu)
        while len(self.lines) < self.length:
            self.r.choices(items, weights)[0]()
        self.emit("li x28, 1")
        self.emit("li x29, 0xff8")
        self.emit("sw x28, 0(x29)")
        self.lines.append("1:  j 1b")
        return "\n".join(self.lines) + "\n"


def assemble(src, workdir, name, prefix="riscv64-unknown-elf-"):
    here = os.path.dirname(os.path.abspath(__file__))
    s = os.path.join(workdir, name + ".S")
    elf = os.path.join(workdir, name + ".elf")
    binf = os.path.join(workdir, name + ".bin")
    with open(s, "w") as f:
        f.write(src)
    subprocess.run([prefix + "gcc", "-march=rv32i", "-mabi=ilp32", "-nostdlib",
                    "-nostartfiles", "-Wl,--no-warn-rwx-segments",
                    "-T", os.path.join(here, "rand.ld"), s, "-o", elf], check=True)
    subprocess.run([prefix + "objcopy", "-O", "binary", elf, binf], check=True)
    with open(binf, "rb") as f:
        return f.read()


if __name__ == "__main__":
    import sys
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    print(Gen(seed).build())
