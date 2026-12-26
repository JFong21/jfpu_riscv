"""Functional coverage model for rv32i_core, as plain-Python covergroups.

Three samplers feed one bin table:

    sample_insn()  every instruction the ISS executes, with the register values it read
                   and wrote. Instruction, operand, result and memory bins, the RAW
                   producer x consumer x distance cross, and control-flow bins.
    sample_pipe()  one bit vector a cycle out of rv32i_tb_top (PIPE_EVENTS below):
                   forwarding mux selects, stalls, redirects, the register-file bypass.
                   These are what the RTL actually did, not what the program implies.
    sample_wb()    each Wishbone request the slave takes: lanes, back-to-back pairs.

Every bin is enumerated up front in all_bins(), so a hole is a bin with a zero count,
never a bin nobody thought to name. Bins that cannot occur in a memory config are left
out of that config's list (CFG_ONLY), and bins that must never be hit are ILLEGAL: the
test fails if one shows up.
"""

import collections

MASK32 = 0xFFFFFFFF
IO_BASE, IO_MASK = 0x10000000, 0xF0000000
RAM_BYTES = 4096


def s32(v):
    v &= MASK32
    return v - (1 << 32) if v >> 31 else v


def sext(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


# ---------------------------------------------------------------- decode
R_OPS = {(0, 0): "add", (0, 0x20): "sub", (1, 0): "sll", (2, 0): "slt", (3, 0): "sltu",
         (4, 0): "xor", (5, 0): "srl", (5, 0x20): "sra", (6, 0): "or", (7, 0): "and"}
I_OPS = {0: "addi", 2: "slti", 3: "sltiu", 4: "xori", 6: "ori", 7: "andi", 1: "slli"}
BR_OPS = {0: "beq", 1: "bne", 4: "blt", 5: "bge", 6: "bltu", 7: "bgeu"}
LD_OPS = {0: "lb", 1: "lh", 2: "lw", 4: "lbu", 5: "lhu"}
ST_OPS = {0: "sb", 1: "sh", 2: "sw"}

R_NAMES = list(R_OPS.values())
I_NAMES = ["addi", "slti", "sltiu", "xori", "ori", "andi", "slli", "srli", "srai"]
SHIFTS_R = ["sll", "srl", "sra"]
SHIFTS_I = ["slli", "srli", "srai"]
MDU_OPS = {0: "mul", 1: "mulh", 2: "mulhsu", 3: "mulhu", 4: "div", 5: "divu", 6: "rem", 7: "remu"}
MDU_NAMES = list(MDU_OPS.values())
NN_OPS = {0: "nn.mac", 1: "nn.acc", 2: "nn.rq"}        # Xjfnn (rv32i_nnu), custom-0
NN_NAMES = list(NN_OPS.values())
CSR_OPS = {1: "csrrw", 2: "csrrs", 3: "csrrc", 5: "csrrwi", 6: "csrrsi", 7: "csrrci"}
ALL_OPS = (R_NAMES + I_NAMES + list(LD_OPS.values()) + list(ST_OPS.values())
           + list(BR_OPS.values()) + ["lui", "auipc", "jal", "jalr", "fence", "ecall", "ebreak",
                                      "mret", "wfi"] + list(CSR_OPS.values()) + MDU_NAMES + NN_NAMES)

# rv32i_pkg's CSR list. writes to the read-only ones (address bits 11:10 = 11) are illegal
CSR_NAMES = {
    0x300: "mstatus", 0x301: "misa", 0x304: "mie", 0x305: "mtvec", 0x310: "mstatush",
    0x340: "mscratch", 0x341: "mepc", 0x342: "mcause", 0x343: "mtval", 0x344: "mip",
    0xB00: "mcycle", 0xB02: "minstret", 0xB80: "mcycleh", 0xB82: "minstreth",
    0xC00: "cycle", 0xC01: "time", 0xC02: "instret", 0xC80: "cycleh", 0xC81: "timeh",
    0xC82: "instreth", 0xF11: "mvendorid", 0xF12: "marchid", 0xF13: "mimpid",
    0xF14: "mhartid", 0xF15: "mconfigptr",
}
CSR_WRITABLE = [n for a, n in CSR_NAMES.items() if a >> 10 != 3]
ILLEGAL_KINDS = ["compressed", "zero", "opcode", "funct3", "funct7", "system", "csr_addr",
                 "csr_ro_write", "nn_rd", "nn_rs2"]
TIMER_BASE = 0x1F000000
TIMER_REGS = {0x0000: "msip", 0x4000: "mtimecmp", 0x4004: "mtimecmp", 0xBFF8: "mtime",
              0xBFFC: "mtime"}


class Insn:
    __slots__ = ("w", "op", "rd", "rs1", "rs2", "f3", "f7", "name", "cls",
                 "uses1", "uses2", "writes", "imm")

    def __init__(self, w):
        self.w = w
        op = self.op = w & 0x7F
        self.rd, self.f3 = (w >> 7) & 31, (w >> 12) & 7
        self.rs1, self.rs2, self.f7 = (w >> 15) & 31, (w >> 20) & 31, w >> 25
        self.imm = 0
        n, cls = None, None
        if op == 0x33 and self.f7 == 1:
            n, cls = MDU_OPS[self.f3], "mdu"
        elif op == 0x0B:
            n, cls = NN_OPS.get(self.f3), "nn"
        elif op == 0x33:
            n, cls = R_OPS.get((self.f3, self.f7)), "alu_rr"
        elif op == 0x13:
            if self.f3 == 5:
                n = "srai" if self.f7 == 0x20 else "srli"
            else:
                n = I_OPS.get(self.f3)
            cls = "alu_ri"
            self.imm = sext(w >> 20, 12)
        elif op == 0x03:
            n, cls = LD_OPS.get(self.f3), "load"
            self.imm = sext(w >> 20, 12)
        elif op == 0x23:
            n, cls = ST_OPS.get(self.f3), "store"
            self.imm = sext(((w >> 25) << 5) | self.rd, 12)
        elif op == 0x63:
            n, cls = BR_OPS.get(self.f3), "branch"
            self.imm = sext(((w >> 31) << 12) | (((w >> 7) & 1) << 11)
                            | (((w >> 25) & 0x3F) << 5) | (((w >> 8) & 0xF) << 1), 13)
        elif op == 0x37:
            n, cls = "lui", "lui"
        elif op == 0x17:
            n, cls = "auipc", "auipc"
        elif op == 0x6F:
            n, cls = "jal", "jal"
            self.imm = sext(((w >> 31) << 20) | (((w >> 12) & 0xFF) << 12)
                            | (((w >> 20) & 1) << 11) | (((w >> 21) & 0x3FF) << 1), 21)
        elif op == 0x67:
            n, cls = "jalr", "jalr"
            self.imm = sext(w >> 20, 12)
        elif op == 0x0F:
            n, cls = "fence", "sys"
        elif op == 0x73 and self.f3 == 0:
            n = {0x00000073: "ecall", 0x00100073: "ebreak", 0x30200073: "mret",
                 0x10500073: "wfi"}.get(w)
            cls = "sys"
        elif op == 0x73:
            n = CSR_OPS.get(self.f3)
            cls = "csr" if n else None
            self.imm = w >> 20                     # the CSR address
        self.name, self.cls = n, cls
        csr_reg = cls == "csr" and not self.f3 & 4
        self.uses1 = cls in ("alu_rr", "alu_ri", "load", "store", "branch", "jalr", "mdu", "nn") or csr_reg
        self.uses2 = cls in ("alu_rr", "store", "branch", "mdu") or (cls == "nn" and self.f3 != 1)
        self.writes = cls in ("alu_rr", "alu_ri", "load", "lui", "auipc", "jal", "jalr", "csr",
                              "mdu") or (cls == "nn" and self.f3 != 0)


# ---------------------------------------------------------------- value classes
VAL_CLASSES = ["zero", "one", "neg_one", "min_int", "max_int", "pos", "neg"]
IMM_CLASSES = ["zero", "one", "neg_one", "max_imm", "min_imm", "pos", "neg"]
SHAMT_CLASSES = ["sh0", "sh1", "sh31", "sh_mid"]
SHAMT_R_CLASSES = SHAMT_CLASSES + ["sh_hi_bits"]     # rs2 >= 32: only [4:0] may count


def val_class(v):
    v &= MASK32
    if v == 0:
        return "zero"
    if v == 1:
        return "one"
    if v == MASK32:
        return "neg_one"
    if v == 0x80000000:
        return "min_int"
    if v == 0x7FFFFFFF:
        return "max_int"
    return "neg" if v >> 31 else "pos"


def imm_class(i):
    return {0: "zero", 1: "one", -1: "neg_one", 2047: "max_imm", -2048: "min_imm"}.get(
        i, "neg" if i < 0 else "pos")


def shamt_class(v, reg=False):
    if reg and v > 31:
        return "sh_hi_bits"
    s = v & 31
    return {0: "sh0", 1: "sh1", 31: "sh31"}.get(s, "sh_mid")


# ---------------------------------------------------------------- the RAW cross
PRODUCERS = ["alu", "load", "lui", "auipc", "jal", "jalr", "mdu", "nn"]
CONSUMERS = ["alu_rs1", "alu_rs2", "br_rs1", "br_rs2", "ld_base", "st_base", "st_data",
             "jalr_base", "mdu_rs1", "mdu_rs2", "nn_rs1", "nn_rs2"]
DISTANCES = [1, 2, 3]


def producer_class(i):
    return {"alu_rr": "alu", "alu_ri": "alu"}.get(i.cls, i.cls)


# ---------------------------------------------------------------- pipeline events
# bit order of rv32i_tb_top's cov_ev vector - keep the two in step
PIPE_EVENTS = [
    "fwd_a:mem:alu", "fwd_a:mem:br", "fwd_a:mem:st", "fwd_a:mem:ld", "fwd_a:mem:jalr",
    "fwd_a:wb:alu", "fwd_a:wb:br", "fwd_a:wb:st", "fwd_a:wb:ld", "fwd_a:wb:jalr",
    "fwd_b:mem:alu_rr", "fwd_b:mem:br", "fwd_b:mem:st",
    "fwd_b:wb:alu_rr", "fwd_b:wb:br", "fwd_b:wb:st",
    "fwd_prio:a", "fwd_prio:b",             # EX/MEM and MEM/WB both have the reg, MEM wins
    "fwd_x0:mem", "fwd_x0:wb",              # an x0 write sits where a forward would match
    "rf_bypass:rs1", "rf_bypass:rs2",       # register file write-first bypass used in ID
    "stall:ex:rs1", "stall:ex:rs2",         # load in MEM, consumer waits in EX (one behind)
    "stall:mem:rs1", "stall:mem:rs2",       # LATE_LOAD: load in WB, consumer waits in EX (two behind)
    "stall:two_cycles",                     # stall in back-to-back cycles
    "stall:with_redirect",                  # a held branch's (stale) compare says taken: hold wins
    "redirect:branch", "redirect:jal", "redirect:jalr",
    "redirect:kills_id",                    # a valid instruction in ID was flushed
    "fwd_wb:load",                          # WB forwards a load's data into EX
    "stall:ld_x0",                          # load to x0 in EX with a consumer reading x0
    # traps and interrupts, all taken in EX
    "trap:irq_kills_id", "trap:exc_kills_id",   # the flush behind a trap hit a valid ID
    "trap:irq_beats_redirect",              # interrupt on a taken branch/jump: trap wins
    "trap:irq_kills_load", "trap:irq_kills_store", "trap:irq_kills_csr", "trap:irq_kills_mret",
    "trap:irq_beats_exc",                   # interrupt on an ecall/ebreak/illegal
    "trap:irq_during_stall",                # interrupt due while EX waits on a load: it waits too
    "trap:irq_older_load",                  # the load ahead in MEM still completes
    "trap:csr_src_fwd_mem", "trap:csr_src_fwd_wb",  # a CSR write's rs1 forwarded
    "trap:pending_masked_ie",               # a line high but its mie bit clear
    "trap:pending_masked_mie",              # enabled in mie, but mstatus.MIE = 0
    "trap:prio_soft_over_timer", "trap:prio_ext_over_soft",
    "trap:irq_after_mret",                  # interrupt on the first instruction back
    "trap:squashed_exc",                    # an illegal/ecall flushed out of EX: no trap
    # misaligned exceptions (the ISS stream has the per-instruction bins)
    "trap:misalign_br_not_taken",           # a branch to a misaligned target, not taken: no trap
    "trap:misalign_store_behind_store",     # the older store in MEM still lands
    "trap:misalign_base_fwd",               # the faulting address came through a forward
    "trap:misalign_br_fwd",                 # a taken misaligned branch on forwarded operands
    "trap:irq_beats_misalign",              # an interrupt on an instruction that would fault
    # bus wait states: the whole pipeline frozen (rv32i_dbus stall)
    "wait:ack",                             # WB's access waits for its ack
    "wait:stall_i",                         # MEM's request held off by stall_i
    "wait:both",                            # never: no request goes out while one waits
    "wait:load_use",                        # frozen on top of a load-use stall
    "wait:redirect",                        # a taken branch/jump waits in EX
    "wait:irq_due",                         # an interrupt waits for the freeze to end
    "wait:exc_in_ex",                       # an exception waits for it too
    "wait:csr_in_ex",                       # a CSR access waits (no double write)
    "wait:timer_in_mem",                    # a timer access waits (a write lands once)
    "wait:ram_store_in_mem",                # a RAM store sits in MEM while frozen
    "wait:held_timer", "wait:held_ram", "wait:held_io",  # WB's load data kept while MEM stalls
    "wait:load", "wait:store",              # the access waiting for its ack
    "wait:ack_long",                        # three or more cycles waiting for one ack
    "wait:stb_on_ack",                      # the next request goes out in the ack cycle
    "wait:stall_i_idle",                    # stall_i high with no request: ignored
    "wait:stb_while_waiting",               # never: a second request before the ack
    # M extension (rv32i_mdu): an M instruction waits in EX for its result
    "mdu:start_fwd_a:mem", "mdu:start_fwd_a:wb",    # an operand forwarded as it starts
    "mdu:start_fwd_b:mem", "mdu:start_fwd_b:wb",
    "mdu:drains_mem",                       # an older instruction leaves MEM while it runs
    "mdu:drains_wb_operand",                # WB writes one of its source registers meanwhile
    "mdu:start_held",                       # a bus wait delays the start
    "mdu:wait_while_running",               # a bus wait while it computes
    "mdu:done_held",                        # result ready, a bus wait keeps it in EX
    "mdu:irq_waits",                        # an interrupt comes due while it runs
    "mdu:irq_takes",                        # ... and is taken on it once the result is in
    "mdu:back_to_back",                     # the next M instruction starts right away
    "mdu:busy_load_use",                    # the M instruction itself waits on a load first
    "mdu:mul_done", "mdu:div_done",         # each kind finished
    "mdu:result_fwd:mem", "mdu:result_fwd:wb",  # its result forwarded on from EX/MEM, MEM/WB
    "mdu:busy_redirect",                    # never: a redirect while it waits
    "mdu:busy_retire",                      # never: EX retires or traps while it waits
    # branch prediction (rv32i_btb, docs/branch_prediction.md)
    "bp:taken",                             # a predicted branch taken: fetch was already there
    "bp:taken_fwd",                         # ... its compare on a forwarded operand
    "bp:jal",                               # a predicted jal
    "bp:fallthrough",                       # predicted taken, not taken: redirect to pc + 4
    "bp:fallthrough_fwd",                   # ... on a forwarded operand
    "bp:hit_not_predicted",                 # in the table, counter said not taken, was taken
    "bp:alloc",                             # a taken branch or jal put in (or replaced)
    "bp:ctr_to_taken", "bp:ctr_to_not_taken",   # the counter crosses the middle
    "bp:ctr_ceiling", "bp:ctr_floor",       # ... and saturates
    "bp:held_mdu",                          # a predicted instruction waits in ID behind an M one
    "bp:held_wait",                         # a predicted one in EX frozen by a bus wait
    "bp:held_load_use",                     # ... or waiting on a load
    "bp:irq_on_predicted",                  # an interrupt taken on a predicted one
    "bp:pending_miss",                      # IF's pc is in the table but its update is waiting
    "bp:replay",                            # never: the table disagreed with the program
    "bp:stale",                             # never: a hit that isn't the instruction put in
    # Xjfnn (rv32i_nnu, docs/nn_extension.md). "rd op" = nn.acc or nn.rq, which waits in EX
    "nn:mac_back_to_back",                  # an nn.mac retires right behind another
    "nn:mac_fwd",                           # an nn.mac's operand forwarded as it retires
    "nn:mac_held",                          # an nn.mac waits in EX (bus wait or load-use)
    "nn:irq_kills_mac",                     # an interrupt taken on an nn.mac: it must not count
    "nn:drain_wait",                        # a rd op waits for older nn.macs to land
    "nn:start_held",                        # a bus wait or load-use delays a rd op's start
    "nn:start_fwd",                         # a rd op's operand forwarded as it starts
    "nn:irq_waits",                         # an interrupt comes due while a rd op waits
    "nn:irq_takes_rd",                      # ... and is taken on it: the accumulator keeps its value
    "nn:result_fwd:mem", "nn:result_fwd:wb",    # nn.acc/nn.rq result forwarded on
    "nn:acc_done", "nn:rq_done",            # each kind retired
    "nn:busy_retire",                       # never: EX commits or traps while a rd op waits
]

# bins that only exist in one memory config: dmem sync (LATE_LOAD) or async
CFG_ONLY = {
    "stall:mem:rs1": "d1", "stall:mem:rs2": "d1", "stall:two_cycles": "d1",
    "fwd_wb:load": "d0",
}
# a hit on one of these is a bug
ILLEGAL = {
    "stall:ld_x0": "load to x0 must never stall its consumer",
    "wait:both": "MEM must not issue a request while WB still waits for an ack",
    "wait:stb_while_waiting": "a second Wishbone request went out before the first was acked",
    "mdu:busy_redirect": "nothing may redirect while an M instruction waits in EX",
    "mdu:busy_retire": "EX must not commit or trap while its M instruction has no result",
    "nn:busy_retire": "EX must not commit or trap while its nn.acc/nn.rq has no result",
    "bp:replay": "a replay means a table entry didn't match the (read-only) program",
    "bp:stale": "a table hit must be the same branch or jal that was put in",
}
ILLEGAL_CFG = {
    "d1": {"fwd_wb:load": "with DMEM_SYNC=1 WB must never forward a load (the timing fix)"},
}

WB_SELS = ["0001", "0010", "0100", "1000", "0011", "1100", "1111"]

# misaligned exceptions: every bad offset of every size, IO and timer addresses (nothing must
# reach the bus or the timer), jumps and every taken branch kind
MIS_OFFS = {"lh": (1, 3), "lhu": (1, 3), "sh": (1, 3), "lw": (1, 2, 3), "sw": (1, 2, 3)}
MIS_BINS = ([f"misalign:{n}:off{o}" for n, offs in MIS_OFFS.items() for o in offs]
            + [f"misalign:{n}:io" for n in MIS_OFFS] + ["misalign:ld:timer", "misalign:st:timer"]
            + ["misalign:jal", "misalign:jalr"]
            + [f"misalign:{b}_taken" for b in BR_OPS.values()])
# the offsets a load or store may use without trapping
LEGAL_OFFS = {"lb": range(4), "lbu": range(4), "sb": range(4), "lh": (0, 2), "lhu": (0, 2),
              "sh": (0, 2), "lw": (0,), "sw": (0,)}


class Coverage:
    def __init__(self, cfg="i0d0"):
        self.cfg = cfg
        self.bins = collections.Counter()
        self.illegal = []
        self._reset_stream()

    def _reset_stream(self):
        self.idx = 0
        self.last_write = {}       # reg -> (dynamic index, producer Insn, was IO load)
        self.hist = {}             # reg -> dynamic indices of its last two writes
        self.prev = None           # (pc, Insn, redirected)
        self.prev_store = None     # (idx, word address)
        self.pipe_prev = 0
        self.wb_prev = None

    def new_program(self):
        """Called at reset: distances and pairs must not span two programs."""
        self._reset_stream()

    # ------------------------------------------------------------ bin list
    @staticmethod
    def all_bins(cfg="i0d0"):
        dsync = "d1" if cfg.replace("_dual", "").endswith("d1") else "d0"
        b = [f"op:{n}" for n in ALL_OPS]
        for n in R_NAMES:
            b += [f"{n}:rd_x0", f"{n}:rs1_x0", f"{n}:rs2_x0", f"{n}:rd_eq_rs1", f"{n}:rs1_eq_rs2"]
            b += [f"{n}:a:{c}" for c in VAL_CLASSES]
            b += [f"{n}:b:{c}" for c in (SHAMT_R_CLASSES if n in SHIFTS_R else VAL_CLASSES)]
        for n in I_NAMES:
            b += [f"{n}:rd_x0", f"{n}:rs1_x0", f"{n}:rd_eq_rs1"]
            b += [f"{n}:a:{c}" for c in VAL_CLASSES]
            b += [f"{n}:imm:{c}" for c in (SHAMT_CLASSES if n in SHIFTS_I else IMM_CLASSES)]
        # M extension: operands like R-type, and the spec's special cases
        for n in MDU_NAMES:
            b += [f"{n}:rd_x0", f"{n}:rs1_x0", f"{n}:rs2_x0", f"{n}:rd_eq_rs1", f"{n}:rs1_eq_rs2"]
            b += [f"{n}:a:{c}" for c in VAL_CLASSES] + [f"{n}:b:{c}" for c in VAL_CLASSES]
        b += [f"{n}:by_zero" for n in ("div", "divu", "rem", "remu")]
        b += ["div:overflow", "rem:overflow"]                     # INT_MIN / -1
        b += [f"{n}:signs:{s}" for n in ("mulh", "mulhsu", "div", "rem")
              for s in ("pp", "pn", "np", "nn")]
        b += ["mul:wide", "mulhu:hi_nonzero", "divu:big_divisor", "remu:big_divisor",
              "div:exact", "rem:nonzero"]
        # Xjfnn: every accumulator for each op, register corners, the dot product's and
        # requant's corners
        b += [f"{n}:acc{k}" for n in NN_NAMES for k in range(4)]
        b += ["nn.mac:rs1_x0", "nn.mac:rs2_x0", "nn.mac:rs1_eq_rs2",
              "nn.acc:rd_x0", "nn.acc:rs1_x0", "nn.acc:rd_eq_rs1",
              "nn.rq:rd_x0", "nn.rq:rs2_x0", "nn.rq:rd_eq_rs1"]
        b += ["nn.mac:dot_pos", "nn.mac:dot_neg", "nn.mac:dot_zero", "nn.mac:dot_max",
              "nn.mac:dot_min", "nn.mac:mixed_signs"]
        b += ["nn.rq:sat_hi", "nn.rq:sat_lo", "nn.rq:relu_zero", "nn.rq:in_range_neg",
              "nn.rq:in_range_pos", "nn.rq:s0", "nn.rq:s31", "nn.rq:m0", "nn.rq:junk_cfg_bits"]
        # result corners
        b += ["add:ovf", "add:carry", "add:res_zero", "addi:ovf", "addi:carry", "addi:res_zero",
              "sub:ovf", "sub:borrow", "sub:res_zero"]
        for n in ("slt", "sltu", "slti", "sltiu"):
            b += [f"{n}:true", f"{n}:false", f"{n}:eq"]
        b += ["slt:sign_split", "sltu:sign_split", "slti:sign_split", "sltiu:sign_split",
              "sra:neg_fill", "srai:neg_fill", "srl:neg_in", "srli:neg_in",
              "xor:res_zero", "and:res_zero", "or:res_neg_one", "andi:res_zero", "ori:res_neg_one"]
        # branches
        for n in BR_OPS.values():
            b += [f"{n}:{t}:{d}" for t in ("taken", "not_taken") for d in ("fwd", "back")]
            b += [f"{n}:eq_operands", f"{n}:rs1_x0", f"{n}:rs2_x0"]
        b += [f"{n}:sign_split:{t}" for n in ("blt", "bge", "bltu", "bgeu")
              for t in ("taken", "not_taken")]
        b += ["br:target_next"]
        # jumps and upper immediates
        b += ["jal:rd_x0", "jal:rd_link", "jal:fwd", "jal:back",
              "jalr:rd_x0", "jalr:rd_eq_rs1", "jalr:lsb_cleared", "jalr:imm_neg", "jalr:imm_pos",
              "jalr:imm_zero", "jalr:fwd", "jalr:back",
              "lui:rd_x0", "lui:imm_zero", "lui:imm_neg", "lui:imm_max",
              "auipc:rd_x0", "auipc:imm_zero", "auipc:imm_neg", "auipc:pc_nonzero"]
        # memory
        for n in LD_OPS.values():
            b += [f"{n}:off{o}" for o in LEGAL_OFFS[n]]
            b += [f"{n}:io", f"{n}:ram", f"{n}:alias", f"{n}:rd_x0", f"{n}:rd_eq_rs1",
                  f"{n}:imm_neg", f"{n}:imm_pos"]
        b += ["lb:val_neg", "lb:val_pos", "lh:val_neg", "lh:val_pos",
              "lbu:val_msb", "lhu:val_msb", "lw:val_neg"]
        b += [f"{n}:io_off{o}" for n in LD_OPS.values() for o in LEGAL_OFFS[n]]
        for n in ST_OPS.values():
            b += [f"{n}:off{o}" for o in LEGAL_OFFS[n]]
            b += [f"{n}:io", f"{n}:ram", f"{n}:alias", f"{n}:data_x0", f"{n}:imm_neg", f"{n}:imm_pos"]
        b += [f"{n}:io_off{o}" for n in ST_OPS.values() for o in LEGAL_OFFS[n]]
        b += ["mem:st_ld_same_word:d1", "mem:st_ld_same_word:d2", "mem:st_ld_same_word:d3",
              "mem:st_st_same_word:d1"]
        # registers: every one written, every one read on each port
        b += [f"rd:x{r}" for r in range(1, 32)]
        b += [f"rs1:x{r}" for r in range(32)]
        b += [f"rs2:x{r}" for r in range(32)]
        # RAW producer x consumer x distance
        b += [f"raw:{p}:{c}:d{d}" for p in PRODUCERS for c in CONSUMERS for d in DISTANCES]
        # a CSR read as the producer, and a CSR write's rs1 as the consumer
        b += [f"raw:csr:{c}:d{d}" for c in ("alu_rs1", "alu_rs2", "br_rs1", "st_data")
              for d in DISTANCES]
        b += [f"raw:{p}:csr_src:d{d}" for p in ("alu", "load") for d in DISTANCES]
        b += ["raw:both_ops_d1", "raw:rs1_d1_rs2_d2", "raw:rs1_d2_rs2_d1",
              "raw:prio_d1_over_d2", "raw:prio_d2_over_d3", "raw:x0_producer_d1",
              "raw:io_load:d1", "raw:io_load:d2"]
        # control flow and what a redirect squashes
        b += [f"squash:slot{s}:{c}" for s in (1, 2)
              for c in ("alu", "load", "store", "branch", "jump", "mdu", "writer_read")]
        b += ["ctrl:redirect_after_redirect", "ctrl:pc_high", "ctrl:pc_wrap_down"]
        # pipeline and bus, from the RTL
        b += [f"pipe:{e}" for e in PIPE_EVENTS
              if e not in ILLEGAL and CFG_ONLY.get(e, dsync) == dsync]
        b += [f"wb:rd_sel_{s}" for s in WB_SELS] + [f"wb:wr_sel_{s}" for s in WB_SELS]
        b += ["wb:b2b:rd_rd", "wb:b2b:rd_wr", "wb:b2b:wr_rd", "wb:b2b:wr_wr"]
        # CSRs and traps, from the ISS stream (sample_insn, sample_trap)
        b += [f"csr:rd:{n}" for n in CSR_NAMES.values()]
        b += [f"csr:wr:{n}" for n in CSR_WRITABLE]
        b += [f"{n}:rd_x0" for n in CSR_OPS.values()]
        b += [f"{n}:no_write" for n in ("csrrs", "csrrc", "csrrsi", "csrrci")]
        b += [f"illegal:{k}" for k in ILLEGAL_KINDS]
        b += MIS_BINS
        b += ["trap:exc:illegal", "trap:exc:ebreak", "trap:exc:ecall", "trap:exc:misalign_fetch",
              "trap:exc:misalign_load", "trap:exc:misalign_store",
              "trap:irq:msi", "trap:irq:mti", "trap:irq:mei",
              "trap:vectored:irq", "trap:vectored:exc", "trap:direct:irq",
              "trap:pc_high", "mret:mpie0", "mret:mpie1", "mret:pc_high"]
        b += [f"timer:{'wr' if w else 'rd'}:{r}" for r in ("msip", "mtimecmp", "mtime")
              for w in (0, 1)]
        # reset, sampled by ResetTest
        b += ["reset:mid_program", "reset:during_wb_req", "reset:during_wb_ack",
              "reset:during_stall", "reset:during_redirect", "reset:during_bus_wait",
              "reset:rf_cleared"]
        return b

    # ------------------------------------------------------------ instruction stream
    def hit(self, name):
        self.bins[name] += 1

    def sample_insn(self, pc, w, next_pc, before, after, mem_word=None):
        i = Insn(w)
        H = self.bins
        n = i.name
        a, b = before[i.rs1], before[i.rs2]
        if n is None:
            self.prev = None
            self.idx += 1
            return
        H[f"op:{n}"] += 1

        if i.uses1:
            H[f"rs1:x{i.rs1}"] += 1
        if i.uses2:
            H[f"rs2:x{i.rs2}"] += 1
        if i.writes and i.rd:
            H[f"rd:x{i.rd}"] += 1
        res = after[i.rd] if i.rd else None

        if i.cls == "alu_rr":
            self._alu_common(i, n, a)
            if i.rs2 == 0:
                H[f"{n}:rs2_x0"] += 1
            if i.rs1 == i.rs2:
                H[f"{n}:rs1_eq_rs2"] += 1
            H[f"{n}:b:{shamt_class(b, True) if n in SHIFTS_R else val_class(b)}"] += 1
            self._alu_result(n, a, b, w)
        elif i.cls == "mdu":
            self._alu_common(i, n, a)
            if i.rs2 == 0:
                H[f"{n}:rs2_x0"] += 1
            if i.rs1 == i.rs2:
                H[f"{n}:rs1_eq_rs2"] += 1
            H[f"{n}:b:{val_class(b)}"] += 1
            self._mdu_result(n, a, b)
        elif i.cls == "nn":
            self._nn(i, n, a, b, res)
        elif i.cls == "alu_ri":
            self._alu_common(i, n, a)
            if n in SHIFTS_I:
                H[f"{n}:imm:{shamt_class(i.rs2)}"] += 1
                self._alu_result(n, a, i.rs2, w)
            else:
                H[f"{n}:imm:{imm_class(i.imm)}"] += 1
                self._alu_result(n, a, i.imm & MASK32, w)
        elif i.cls == "branch":
            taken = next_pc != ((pc + 4) & MASK32)
            t = "taken" if taken else "not_taken"
            H[f"{n}:{t}:{'back' if i.imm < 0 else 'fwd'}"] += 1
            if a == b:
                H[f"{n}:eq_operands"] += 1
            if i.rs1 == 0:
                H[f"{n}:rs1_x0"] += 1
            if i.rs2 == 0:
                H[f"{n}:rs2_x0"] += 1
            if n in ("blt", "bge", "bltu", "bgeu") and (s32(a) < s32(b)) != (a < b):
                H[f"{n}:sign_split:{t}"] += 1
            if i.imm == 4:
                H["br:target_next"] += 1
        elif n == "jal":
            H["jal:rd_x0" if i.rd == 0 else "jal:rd_link"] += 1
            H["jal:back" if i.imm < 0 else "jal:fwd"] += 1
        elif n == "jalr":
            tgt = (a + i.imm) & MASK32
            if i.rd == 0:
                H["jalr:rd_x0"] += 1
            if i.rd and i.rd == i.rs1:
                H["jalr:rd_eq_rs1"] += 1
            if tgt & 1:
                H["jalr:lsb_cleared"] += 1
            H["jalr:imm_neg" if i.imm < 0 else ("jalr:imm_zero" if i.imm == 0 else "jalr:imm_pos")] += 1
            H["jalr:back" if (tgt & ~1) <= pc else "jalr:fwd"] += 1
        elif n in ("lui", "auipc"):
            u = w >> 12
            if i.rd == 0:
                H[f"{n}:rd_x0"] += 1
            if u == 0:
                H[f"{n}:imm_zero"] += 1
            if u >> 19:
                H[f"{n}:imm_neg"] += 1
            if n == "lui" and u == 0xFFFFF:
                H["lui:imm_max"] += 1
            if n == "auipc" and pc:
                H["auipc:pc_nonzero"] += 1
        elif i.cls in ("load", "store"):
            self._mem(i, n, a, b, after)
            addr = (a + i.imm) & MASK32
            if addr >> 16 == TIMER_BASE >> 16 and (addr & 0xFFFC) in TIMER_REGS:
                H[f"timer:{'wr' if i.cls == 'store' else 'rd'}:{TIMER_REGS[addr & 0xFFFC]}"] += 1
        elif i.cls == "csr":
            cn = CSR_NAMES.get(i.imm)
            writes = (i.f3 & 3) == 1 or i.rs1 != 0
            if cn and i.rd:
                H[f"csr:rd:{cn}"] += 1
            if cn and writes:
                H[f"csr:wr:{cn}"] += 1
            if i.rd == 0:
                H[f"{n}:rd_x0"] += 1
            if not writes:
                H[f"{n}:no_write"] += 1

        self._raw(i, n)
        self._ctrl(pc, i, next_pc)

        if i.writes and i.rd:
            io = i.cls == "load" and ((a + i.imm) & IO_MASK) == IO_BASE
            self.last_write[i.rd] = (self.idx, i, io)
        elif i.writes and i.rd == 0:
            self.last_write[0] = (self.idx, i, False)
        self.idx += 1

    def _alu_common(self, i, n, a):
        H = self.bins
        if i.rd == 0:
            H[f"{n}:rd_x0"] += 1
        if i.rs1 == 0:
            H[f"{n}:rs1_x0"] += 1
        if i.rd and i.rd == i.rs1:
            H[f"{n}:rd_eq_rs1"] += 1
        H[f"{n}:a:{val_class(a)}"] += 1

    def _alu_result(self, n, a, b, w):
        H = self.bins
        sa, sb = s32(a), s32(b)
        if n in ("add", "addi"):
            r = (a + b) & MASK32
            if (sa + sb) != s32(r):
                H[f"{n}:ovf"] += 1
            if a + b > MASK32:
                H[f"{n}:carry"] += 1
            if r == 0:
                H[f"{n}:res_zero"] += 1
        elif n == "sub":
            if (sa - sb) != s32(a - b):
                H["sub:ovf"] += 1
            if b > a:
                H["sub:borrow"] += 1
            if a == b:
                H["sub:res_zero"] += 1
        elif n in ("slt", "slti", "sltu", "sltiu"):
            signed = n in ("slt", "slti")
            t = (sa < sb) if signed else (a < b)
            H[f"{n}:{'true' if t else 'false'}"] += 1
            if a == b:
                H[f"{n}:eq"] += 1
            if (sa < sb) != (a < b):
                H[f"{n}:sign_split"] += 1
        elif n in ("sra", "srai"):
            if a >> 31 and b & 31:
                H[f"{n}:neg_fill"] += 1
        elif n in ("srl", "srli"):
            if a >> 31 and b & 31:
                H[f"{n}:neg_in"] += 1
        elif n == "xor" and a == b:
            H["xor:res_zero"] += 1
        elif n in ("and", "andi") and (a & b) == 0 and a and b:
            H[f"{n}:res_zero"] += 1
        elif n in ("or", "ori") and (a | b) == MASK32 and a != MASK32 and b != MASK32:
            H[f"{n}:res_neg_one"] += 1

    def _mdu_result(self, n, a, b):
        H = self.bins
        sa, sb = s32(a), s32(b)
        if n in ("div", "divu", "rem", "remu") and b == 0:
            H[f"{n}:by_zero"] += 1
            return
        if n in ("div", "rem") and a == 0x80000000 and b == MASK32:
            H[f"{n}:overflow"] += 1
            return
        if n in ("mulh", "div", "rem"):
            H[f"{n}:signs:{'n' if sa < 0 else 'p'}{'n' if sb < 0 else 'p'}"] += 1
        elif n == "mulhsu":
            # rs2 is unsigned, so its "sign" is its top bit, which mulhsu must not read as one
            H[f"{n}:signs:{'n' if sa < 0 else 'p'}{'n' if b >> 31 else 'p'}"] += 1
        if n == "mul" and not -(1 << 31) <= sa * sb < (1 << 31):
            H["mul:wide"] += 1
        if n == "mulhu" and (a * b) >> 32:
            H["mulhu:hi_nonzero"] += 1
        if n in ("divu", "remu") and b >> 31:
            H[f"{n}:big_divisor"] += 1
        if n == "div" and sa % sb == 0 and sa:
            H["div:exact"] += 1
        if n == "rem" and abs(sa) % abs(sb):
            H["rem:nonzero"] += 1

    def _nn(self, i, n, a, b, res):
        H = self.bins
        H[f"{n}:acc{i.f7 & 3}"] += 1
        if n == "nn.mac":
            if i.rs1 == 0:
                H["nn.mac:rs1_x0"] += 1
            if i.rs2 == 0:
                H["nn.mac:rs2_x0"] += 1
            if i.rs1 == i.rs2:
                H["nn.mac:rs1_eq_rs2"] += 1
            prods = [sext(a >> 8 * k, 8) * sext(b >> 8 * k, 8) for k in range(4)]
            d = sum(prods)
            H["nn.mac:dot_zero" if d == 0 else ("nn.mac:dot_pos" if d > 0 else "nn.mac:dot_neg")] += 1
            if d == 4 * 128 * 128:
                H["nn.mac:dot_max"] += 1
            if d == -4 * 128 * 127:
                H["nn.mac:dot_min"] += 1
            if any(p > 0 for p in prods) and any(p < 0 for p in prods):
                H["nn.mac:mixed_signs"] += 1
            return
        if i.rd == 0:
            H[f"{n}:rd_x0"] += 1
        if i.rd and i.rd == i.rs1:
            H[f"{n}:rd_eq_rs1"] += 1
        if n == "nn.acc":
            if i.rs1 == 0:
                H["nn.acc:rs1_x0"] += 1
            return
        if i.rs2 == 0:
            H["nn.rq:rs2_x0"] += 1
        s, relu = (a >> 16) & 31, (a >> 24) & 1
        if s == 0:
            H["nn.rq:s0"] += 1
        if s == 31:
            H["nn.rq:s31"] += 1
        if a & 0xFFFF == 0:
            H["nn.rq:m0"] += 1
        if a & 0xFEE00000:
            H["nn.rq:junk_cfg_bits"] += 1
        if res is not None:
            r = s32(res)
            if r == 127:
                H["nn.rq:sat_hi"] += 1
            elif r == -128 and not relu:
                H["nn.rq:sat_lo"] += 1
            elif r == 0 and relu:
                H["nn.rq:relu_zero"] += 1
            elif r < 0:
                H["nn.rq:in_range_neg"] += 1
            elif r > 0:
                H["nn.rq:in_range_pos"] += 1

    def _mem(self, i, n, a, b, after):
        H = self.bins
        addr = (a + i.imm) & MASK32
        off = addr & 3
        io = (addr & IO_MASK) == IO_BASE
        H[f"{n}:off{off}"] += 1
        if io:
            H[f"{n}:io"] += 1
            H[f"{n}:io_off{off}"] += 1
        else:
            H[f"{n}:ram"] += 1
            if addr >= RAM_BYTES:
                H[f"{n}:alias"] += 1
        if i.imm < 0:
            H[f"{n}:imm_neg"] += 1
        elif i.imm > 0:
            H[f"{n}:imm_pos"] += 1
        word = None if io else (addr & (RAM_BYTES - 1)) >> 2
        if i.cls == "load":
            if i.rd == 0:
                H[f"{n}:rd_x0"] += 1
            elif i.rd == i.rs1:
                H[f"{n}:rd_eq_rs1"] += 1
            v = after[i.rd] if i.rd else None
            if v is not None:
                if n in ("lb", "lh"):
                    H[f"{n}:val_{'neg' if v >> 31 else 'pos'}"] += 1
                elif n == "lw" and v >> 31:
                    H["lw:val_neg"] += 1
                elif n == "lbu" and v & 0x80:
                    H["lbu:val_msb"] += 1
                elif n == "lhu" and v & 0x8000:
                    H["lhu:val_msb"] += 1
            if self.prev_store and word is not None and self.prev_store[1] == word:
                d = self.idx - self.prev_store[0]
                if d <= 3:
                    H[f"mem:st_ld_same_word:d{d}"] += 1
        else:
            if i.rs2 == 0:
                H[f"{n}:data_x0"] += 1
            if word is not None:
                if self.prev_store and self.prev_store[1] == word and \
                        self.idx - self.prev_store[0] == 1:
                    H["mem:st_st_same_word:d1"] += 1
                self.prev_store = (self.idx, word)

    def _raw(self, i, n):
        H = self.bins
        ports = []
        if i.uses1:
            c = {"alu_rr": "alu_rs1", "alu_ri": "alu_rs1", "branch": "br_rs1", "load": "ld_base",
                 "store": "st_base", "jalr": "jalr_base", "csr": "csr_src", "mdu": "mdu_rs1",
                 "nn": "nn_rs1"}[i.cls]
            ports.append((i.rs1, c))
        if i.uses2:
            c = {"alu_rr": "alu_rs2", "branch": "br_rs2", "store": "st_data", "mdu": "mdu_rs2",
                 "nn": "nn_rs2"}[i.cls]
            ports.append((i.rs2, c))
        dists = []
        for r, c in ports:
            if r == 0:
                pw = self.last_write.get(0)
                if pw and self.idx - pw[0] == 1:
                    H["raw:x0_producer_d1"] += 1
                dists.append(None)
                continue
            pw = self.last_write.get(r)
            if not pw:
                dists.append(None)
                continue
            d = self.idx - pw[0]
            dists.append(d)
            if d <= 3:
                H[f"raw:{producer_class(pw[1])}:{c}:d{d}"] += 1
                if pw[2] and d <= 2:
                    H[f"raw:io_load:d{d}"] += 1
                # an older write to the same reg also within reach: the younger has to win
                if d in (1, 2):
                    older = self._older_writer(r, pw[0])
                    if older == 1:
                        H["raw:prio_d1_over_d2" if d == 1 else "raw:prio_d2_over_d3"] += 1
        if len(dists) == 2 and None not in dists and ports[0][0] != ports[1][0]:
            pair = tuple(dists)
            if pair == (1, 2):
                H["raw:rs1_d1_rs2_d2"] += 1
            elif pair == (2, 1):
                H["raw:rs1_d2_rs2_d1"] += 1
        if len(dists) == 2 and dists[0] == 1 and dists[1] == 1:
            H["raw:both_ops_d1"] += 1

    def _older_writer(self, r, idx):
        # distance from the youngest write of r to the one before it, if we recorded it
        h = self.hist.get(r)
        if h and len(h) >= 2 and h[-1] == idx:
            return h[-1] - h[-2]
        return None

    def _ctrl(self, pc, i, next_pc):
        H = self.bins
        if i.writes and i.rd:
            h = self.hist.setdefault(i.rd, [])
            h.append(self.idx)
            if len(h) > 2:
                del h[0]
        redirected = next_pc != ((pc + 4) & MASK32)
        if redirected and self.prev and self.prev[2]:
            H["ctrl:redirect_after_redirect"] += 1
        if pc >= RAM_BYTES:
            H["ctrl:pc_high"] += 1
            if next_pc < RAM_BYTES:
                H["ctrl:pc_wrap_down"] += 1
        self.prev = (pc, i, redirected)

    def sample_trap(self, kind, code, vectored, pc, ins=None, reason=None, mis=None):
        """A trap the ISS took: kind "exc" (ins/reason set for an illegal one, mis = the ISS's
        (cause, mtval, kind) for a misaligned one) or "irq"."""
        H = self.bins
        if kind == "exc":
            H[f"trap:exc:{ {0: 'misalign_fetch', 2: 'illegal', 3: 'ebreak', 4: 'misalign_load', 6: 'misalign_store', 11: 'ecall'}[code] }"] += 1
            if mis is not None:
                _, addr, n = mis
                if code == 0:
                    H[f"misalign:{n}"] += 1
                elif addr >> 16 == TIMER_BASE >> 16:
                    H[f"misalign:{'st' if code == 6 else 'ld'}:timer"] += 1
                elif (addr & IO_MASK) == IO_BASE:
                    H[f"misalign:{n}:io"] += 1
                else:
                    H[f"misalign:{n}:off{addr & 3}"] += 1
            if code in (3, 11):
                H[f"op:{ {3: 'ebreak', 11: 'ecall'}[code] }"] += 1
            if reason:
                H[f"illegal:{reason}"] += 1
            if vectored:
                H["trap:vectored:exc"] += 1
        else:
            H[f"trap:irq:{ {3: 'msi', 7: 'mti', 11: 'mei'}[code] }"] += 1
            H["trap:vectored:irq" if vectored else "trap:direct:irq"] += 1
        if pc >= RAM_BYTES:
            H["trap:pc_high"] += 1
        # a trap flushes the pipe, so no forward spans it: push the distances out of reach
        self.prev = None
        self.idx += 3

    def sample_mret(self, mpie, target):
        self.bins[f"mret:mpie{mpie}"] += 1
        if target >= RAM_BYTES:
            self.bins["mret:pc_high"] += 1

    def sample_squash(self, slot, w, target_insn):
        """slot 1/2: the word statically after a redirecting instruction, which the core
        fetched and then flushed. target_insn is the instruction that ran instead."""
        i = Insn(w)
        H = self.bins
        c = {"alu_rr": "alu", "alu_ri": "alu", "lui": "alu", "auipc": "alu", "load": "load",
             "store": "store", "branch": "branch", "jal": "jump", "jalr": "jump",
             "mdu": "mdu"}.get(i.cls)
        if c:
            H[f"squash:slot{slot}:{c}"] += 1
        t = Insn(target_insn)
        if i.writes and i.rd and ((t.uses1 and t.rs1 == i.rd) or (t.uses2 and t.rs2 == i.rd)):
            H[f"squash:slot{slot}:writer_read"] += 1

    # ------------------------------------------------------------ pipeline + bus
    def sample_pipe(self, v):
        H = self.bins
        while v:
            low = v & -v
            e = PIPE_EVENTS[low.bit_length() - 1]
            H[f"pipe:{e}"] += 1
            why = ILLEGAL.get(e) or ILLEGAL_CFG.get(self.cfg.replace("_dual", "")[-2:], {}).get(e)
            if why and len(self.illegal) < 10:
                self.illegal.append(f"pipe:{e}: {why}")
            v ^= low

    def sample_wb(self, we, sel):
        s = f"{sel:04b}"
        self.bins[f"wb:{'wr' if we else 'rd'}_sel_{s}"] += 1
        cur = "wr" if we else "rd"
        if self.wb_prev:
            self.bins[f"wb:b2b:{self.wb_prev}_{cur}"] += 1
        self.wb_prev = cur

    def wb_idle(self):
        self.wb_prev = None

    # ------------------------------------------------------------ results
    def merge(self, other):
        self.bins.update(other.bins)
        self.illegal += other.illegal

    def report(self):
        allb = self.all_bins(self.cfg)
        hit = [x for x in allb if self.bins.get(x)]
        groups = collections.OrderedDict()
        for x in allb:
            g = x.split(":")[0]
            if g in R_NAMES + I_NAMES + MDU_NAMES + NN_NAMES or g in LD_OPS.values() or g in ST_OPS.values() \
                    or g in BR_OPS.values() or g in ("lui", "auipc", "jal", "jalr", "br"):
                g = "insn_corners"
            c = groups.setdefault(g, [0, 0])
            c[1] += 1
            c[0] += bool(self.bins.get(x))
        return {"cfg": self.cfg, "hit": len(hit), "total": len(allb),
                "percent": round(100.0 * len(hit) / len(allb), 1),
                "groups": {g: {"hit": h, "total": t} for g, (h, t) in groups.items()},
                "holes": [x for x in allb if not self.bins.get(x)],
                "illegal": self.illegal,
                "bins": dict(sorted(self.bins.items()))}
