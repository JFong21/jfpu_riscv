#!/usr/bin/env python3
"""Inject known pipeline bugs into a private copy of the RTL and check the ISA checks catch them.

Each mutant names the sby task expected to fail. A mutant that passes means the checks have
a blind spot. Runs N mutants in parallel:  python3 formal/mutate.py [jobs [mutant ...]]
"""
import concurrent.futures as cf
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# name: (file, old, new, task that must fail)
MUTANTS = {
    "fwd_priority": ("rv32i_forwarding_unit.sv",
        "assign fwd_a = (mem_RegWrite && (mem_rd != 5'd0) && (mem_rd == ex_rs1)) ? 2'b01 :\n"
        "                   (wb_RegWrite  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs1)) ? 2'b10 :",
        "assign fwd_a = (wb_RegWrite  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs1)) ? 2'b10 :\n"
        "                   (mem_RegWrite && (mem_rd != 5'd0) && (mem_rd == ex_rs1)) ? 2'b01 :",
        "reg_i0d0"),
    "no_ifid_flush": ("rv32i_hazard_unit.sv",
        "assign if_id_flush = redirect_taken;", "assign if_id_flush = 1'b0;", "pc_i0d0"),
    "no_late_load_stall": ("rv32i_hazard_unit.sv",
        "assign mem_hit = LATE_LOAD && mem_MemRead", "assign mem_hit = 1'b0 && mem_MemRead", "reg_i0d1"),
    "sra_is_srl": ("rv32i_alu.sv",
        "alu_op == ALU_SRA  ? sra_result :", "alu_op == ALU_SRA  ? a >> b[4:0] :", "alu_i0d0"),
    "load_use_rs2": ("rv32i_hazard_unit.sv",
        "(id_uses_rs2 && (ex_rd == id_rs2)));", "1'b0);", "reg_i0d0"),
    "jalr_lsb": ("rv32i_target_adder.sv",
        "(rs1 + imm) & ~32'b1", "(rs1 + imm)", "ctrl_i0d0"),
}


def run(name):
    f, old, new, task = MUTANTS[name]
    tmp = tempfile.mkdtemp(prefix=f"mut_{name}_")
    shutil.copytree(os.path.join(ROOT, "rtl"), os.path.join(tmp, "rtl"))
    os.mkdir(os.path.join(tmp, "formal"))
    for x in ("isa.sby", "files.f", "rv32i_isa_formal.sv"):
        shutil.copy(os.path.join(HERE, x), os.path.join(tmp, "formal"))
    p = os.path.join(tmp, "rtl", f)
    s = open(p).read()
    assert old in s, f"{name}: pattern not found in {f}"
    open(p, "w").write(s.replace(old, new, 1))
    r = subprocess.run(["sby", "-f", "isa.sby", task], cwd=os.path.join(tmp, "formal"),
                       capture_output=True, text=True)
    m = re.findall(r"DONE \((\w+)", r.stdout)
    if re.search(r"\(abc bmc3\) returned FAIL", r.stdout):   # no trace from abc, see isa.sby
        m = ["FAIL"]
    fails = re.findall(r"failed assertion \S+\.(\w+)", r.stdout)
    shutil.rmtree(tmp)
    return name, task, (m[-1] if m else "ERROR"), (fails[0] if fails else "")


jobs = int(sys.argv[1]) if len(sys.argv) > 1 else 4
only = sys.argv[2:]
if only:
    MUTANTS = {k: v for k, v in MUTANTS.items() if k in only}
missed = 0
with cf.ThreadPoolExecutor(jobs) as ex:
    for name, task, st, what in ex.map(run, MUTANTS):
        ok = st == "FAIL"
        missed += not ok
        print(f"{'caught' if ok else 'MISSED'}  {name:20s} {task:10s} {what}", flush=True)
print(f"\n{len(MUTANTS) - missed}/{len(MUTANTS)} mutants caught")
sys.exit(1 if missed else 0)
