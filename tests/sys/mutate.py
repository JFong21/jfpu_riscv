#!/usr/bin/env python3
"""Inject known MMU / privilege / atomics bugs into a private copy of the RTL and check that
tests/sys/mmu.S catches each one (docs/mmu.md, "Tests").

Each mutant is built as the sys-test model (MMU=1 A_EXT=1, 256+256-line caches, tb/tb_sys.cpp)
and runs the directed test with fixed and with random memory timing (+rand). A mutant that
passes both means the test has a blind spot. The test binary is the one make sys-test built
(tests/build/rvtests/sys-mmu), so run that first.

    python3 tests/sys/mutate.py [jobs [mutant ...]]
"""
import concurrent.futures as cf
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
ELF = os.path.join(ROOT, "tests", "build", "rvtests", "sys-mmu")

# name: (file, old, new, the first subtest that fails); old is replaced everywhere it occurs
MUTANTS = {
    "no_sum": ("rv32i_mmu.sv",
        "if (p == PRV_S && e.u && (fetch || !sum))", "if (p == PRV_S && e.u && (fetch || 1'b1))", 3),
    "no_mxr": ("rv32i_mmu.sv",
        "else         ok = e.r || (mxr && e.x);", "else         ok = e.r;", 4),
    "no_a_check": ("rv32i_mmu.sv",
        "return !ok || !e.a;", "return !ok;", 5),
    "no_mega_align": ("rv32i_mmu.sv",
        "else if (leaf && lvl && pte[19:10] != 0) f = 2'd1;", "else if (1'b0) f = 2'd1;", 2),
    "no_dtlb_flush": ("rv32i_mmu.sv",
        "for (int k = 0; k < DTLB; k++) dent[k].v <= 1'b0;", ";", 9),
    "no_itlb_flush": ("rv32i_mmu.sv",
        "for (int k = 0; k < ITLB; k++) ient[k].v <= 1'b0;", ";", 19),
    "itlb_no_mask": ("rv32i_mmu.sv",
        "i_hit = !fl_q;", "i_hit = 1'b1;", 19),
    "res_kept_trap": ("rv32i_datapath.sv",
        "else if (trap || mret_take || sret_take)    res_v <= 1'b0;",
        "else if (1'b0)    res_v <= 1'b0;", 12),
    "s_irq_in_m": ("rv32i_csr.sv",
        "assign s_en   = priv_r == PRV_U || (priv_r == PRV_S && st_sie);",
        "assign s_en   = priv_r == PRV_U || st_sie;", 17),
    "sfence_tvm": ("rv32i_control_unit.sv",
        "(is_m || (priv == PRV_S && !tvm));", "(is_m || (priv == PRV_S));", 18),
    # medeleg applied in M too (it must only hand over traps from S and U)
    "deleg_in_m": ("rv32i_csr.sv",
        "priv_r != PRV_M && medeleg", "medeleg", 20),
    # the walker's PTE read takes the bus even when EX is sending MEM an access
    "wslot_always": ("rv32i_datapath.sv",
        "assign w_slot = !(id_ex_q.MemRead", "assign w_slot = 1'b1 || !(id_ex_q.MemRead", 21),
    # a walk running when satp is written isn't thrown away (it fills an entry from the old root)
    "walk_not_killed": ("rv32i_mmu.sv",
        "if (ws != W_IDLE) kill <= 1'b1;", ";", 24),
    # an interrupt may stop an AMO after its read micro-op has written rd
    "no_amo_lock": ("rv32i_datapath.sv",
        "assign amo_lock = xmem && (", "assign amo_lock = 1'b0 && (", 23),
    # the walker's PTE read granted while an earlier bus user is still in WB
    "walk_grant_inwb": ("rv32i_core.sv",
        "w_req && w_slot && !go && !in_wb;", "w_req && w_slot && !go;", 3),
    # S interrupts taken in S mode without sstatus.SIE
    "s_irq_no_sie": ("rv32i_csr.sv",
        "(priv_r == PRV_S && st_sie)", "(priv_r == PRV_S)", 17),
    # U mode may use S pages
    "u_uses_s_page": ("rv32i_mmu.sv",
        "if (p == PRV_U && !e.u)                    ok = 1'b0;", ";", 7),
    "no_mprv": ("rv32i_csr.sv",
        "assign dpriv     = (st_mprv && priv_r == PRV_M) ? mpp_r : priv_r;",
        "assign dpriv     = priv_r;", 11),
    "amo_to_io_ok": ("rv32i_datapath.sv",
        "(id_ex_q.Amo && n_io)", "1'b0", 15),
    # the remembered fetch fault matches any page
    "ifault_any_page": ("rv32i_mmu.sv",
        "ifault_v && ifault_vpn == i_va[31:12] && !fl_q", "ifault_v && !fl_q", 25),
    "mret_keeps_mpp": ("rv32i_csr.sv",
        "mpp_r       <= PRV_U;", "mpp_r       <= mpp_r;", 26),
    "sret_keeps_mprv": ("rv32i_csr.sv",
        "st_spp      <= 1'b0;\n                        st_mprv     <= 1'b0;\n                    end else if (DEBUG",
        "st_spp      <= 1'b0;\n                    end else if (DEBUG", 26),
    # a write to mstatus doesn't refetch: the next load uses the old MPRV
    "mstatus_no_refetch": ("rv32i_control_unit.sv",
        "(csr_addr == CSR_MSTATUS ||", "(1'b0 ||", 27),
    "sc_without_lr": ("rv32i_datapath.sv",
        "n_sc  = res_v && res_a", "n_sc  = res_a", 12),
    "ptr_at_level0": ("rv32i_mmu.sv",
        "else if (!leaf && !lvl)                 f = 2'd1;", "else if (1'b0)                 f = 2'd1;", 29),
    "pte_past_4g": ("rv32i_mmu.sv",
        "else if (pte[31:30] != 2'b00)           f = 2'd2;", "else if (1'b0)           f = 2'd2;", 29),
    "s_fetch_u_sum": ("rv32i_mmu.sv",
        "(fetch || !sum)", "(!sum)", 30),
    "u_counters_free": ("rv32i_control_unit.sv",
        "(is_m || cnt_ok)", "1'b1", 31),
    # built as one of two harts (COH below): an amo or sc that took the bus lock, missed in the
    # TLB and came back from the walker waits for the lock again, which it already holds (the
    # bug that froze two-hart xv6: docs/smp.md)
    "lk_rewait_after_walk": ("rv32i_datapath.sv",
        "!(((lk_s == L_REQ && lk_gnt && lk_gnt_q) || lk_s == L_HOLD) && dr_ok)",
        "!((lk_s == L_REQ && lk_gnt && lk_gnt_q) && dr_ok)", 14, "coh"),
}

# a mutant marked "coh" is built as hart 0 of two (the core's sys-coh-test model): tb_sys grants
# the bus lock itself
COH = ["-GHARTS=2", "-GDC_WB=0", "-GTIMER_EN=0"]


def run(name):
    f, old, new, sub, *kind = MUTANTS[name]
    tmp = tempfile.mkdtemp(prefix=f"sysmut_{name}_")
    try:
        shutil.copytree(os.path.join(ROOT, "rtl"), os.path.join(tmp, "rtl"))
        p = os.path.join(tmp, "rtl", f)
        s = open(p).read()
        assert old in s, f"{name}: pattern not found in {f}"
        open(p, "w").write(s.replace(old, new))
        files = [os.path.join(tmp, l.strip()) for l in open(os.path.join(ROOT, "rv32i_core.f"))
                 if l.strip()]
        b = subprocess.run(
            ["verilator", "--cc", "--exe", "--build", "-j", "2", "-O2", "--trace",
             "--public-flat-rw", "-Wno-fatal", "-Wno-lint", "-Wno-style", "--top-module",
             "rv32i_core", "-Mdir", os.path.join(tmp, "obj"), "+define+RV_TRACE",
             "-GIMEM_SYNC=1", "-GDMEM_SYNC=1", "-GICACHE_SETS=256", "-GDCACHE_SETS=256",
             "-GMMU=1", "-GA_EXT=1", *(COH if kind == ["coh"] else []), *files, os.path.join(ROOT, "tb", "tb_sys.cpp"),
             "-o", "sys_sim"], capture_output=True, text=True)
        if b.returncode:
            return name, sub, "BUILD FAILED", ""
        sim = os.path.join(tmp, "obj", "sys_sim")
        out = []
        for args in ([], ["+rand"]):
            r = subprocess.run([sim, "+quiet", "+timeout=5000000", *args, ELF], capture_output=True, text=True,
                               timeout=600)
            out.append((r.returncode, (r.stdout + r.stderr).strip().splitlines()[-1:]))
        caught = all(rc != 0 for rc, _ in out)
        return name, sub, "caught" if caught else "MISSED", " / ".join(" ".join(t) for _, t in out)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if not os.path.exists(ELF):
    sys.exit(f"{ELF} not found: run make sys-test first")
jobs = int(sys.argv[1]) if len(sys.argv) > 1 else 2
only = sys.argv[2:]
if only:
    MUTANTS = {k: v for k, v in MUTANTS.items() if k in only}
missed = 0
with cf.ThreadPoolExecutor(jobs) as ex:
    for name, sub, st, what in ex.map(run, MUTANTS):
        missed += st != "caught"
        print(f"{st:7s} {name:16s} (subtest {sub:2d})  {what}", flush=True)
print(f"\n{len(MUTANTS) - missed}/{len(MUTANTS)} mutants caught")
sys.exit(1 if missed else 0)
