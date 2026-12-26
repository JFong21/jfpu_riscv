# GDB script (gdb-multiarch -batch -x gdb_test.py <elf>) that debugs a running core through
# OpenOCD and checks what it sees. run_gdb_test.sh starts the simulation and OpenOCD first.
#
# The core starts out running some other program; everything the debugger needs, it does
# through the debug module:
#   reset-halt (ndmreset + haltreq), load the ELF over the system bus into both memories,
#   software breakpoints (ebreak, dcsr.ebreakm), stepping (dcsr.step), hardware breakpoints
#   and watchpoints (the trigger CSRs), register and memory reads and writes, halting a
#   running core, and reading memory while it runs; on a core with the F extension, the
#   floating-point registers and fcsr too.
# Prints "GDB TEST PASS" at the end, or "GDB TEST FAIL: ..." and exits 1 on the first miss.
#
# Works on any target with the symbols of tests/debug/gdb_demo.c (or fw/gdbdemo.c in the SoC),
# so the SoC repo runs it too.
import os
import re
import sys
import gdb

PORT = os.environ.get("GDB_PORT", "3333")
ELF = gdb.current_progspace().filename
checks = 0


def fail(msg):
    print("GDB TEST FAIL: " + msg)
    sys.stdout.flush()
    os._exit(1)


def check(cond, msg):
    global checks
    checks += 1
    if not cond:
        fail(msg)
    print("  ok  " + msg)
    sys.stdout.flush()


def run(cmd):
    return gdb.execute(cmd, to_string=True)


def val(expr):
    return int(gdb.parse_and_eval(expr)) & 0xFFFFFFFF


def pc():
    return val("$pc")


def sym(name):
    return val("&" + name) if not name.startswith("&") else val(name)


def stop_reason():
    # the last stop, as GDB's own event would say it
    return run("info program")


def mix(x):
    x &= 0xFFFFFFFF
    x ^= (x << 13) & 0xFFFFFFFF
    x ^= x >> 17
    x ^= (x << 5) & 0xFFFFFFFF
    return x


gdb.execute("set pagination off")
gdb.execute("set confirm off")
gdb.execute("set remotetimeout 120")
gdb.execute("set architecture riscv:rv32")
gdb.execute("target extended-remote :" + PORT)
print("connected, pc = 0x%08x" % pc())

# ---- reset and load: the target was started with some other program in memory
run("monitor reset halt")
run("flushregs")                                  # GDB doesn't know a monitor command moved pc
check(pc() == 0, "reset halt stops at the reset vector (pc 0)")
out = run("load")
print(out.strip().splitlines()[-1] if out.strip() else "(load said nothing)")
check(pc() == sym("_start"), "load sets pc to _start")
check(val("*(unsigned int *)&bump") == int(run("x/1wx &bump").split()[-1], 16),
      "the loaded code reads back")
cmp = run("compare-sections")
check("MIS-MATCHED" not in cmp, "compare-sections: every loaded section matches")

# ---- software breakpoint, run to it
run("break bump")
run("continue")
check(pc() == sym("bump"), "software breakpoint: stopped at bump")
i0 = val("$a0")
c0 = val("counter")
check(c0 == i0, "bump's argument (a0 = %d) is the number of passes so far (counter = %d)" % (i0, c0))
run("continue")
check(pc() == sym("bump") and val("$a0") == i0 + 1, "continue: the next call, with i + 1")
# bump writes i to the first IO register (the test slave's register 0, the SoC's LEDs): a
# system bus read that goes out over Wishbone
check(val("*(volatile unsigned int *)0x10000000") == i0, "IO read over the bus: the register bump wrote holds %d" % i0)
run("set var *(volatile unsigned int *)0x10000000 = 0x55AA")
check(val("*(volatile unsigned int *)0x10000000") & 0xFFFF == 0x55AA, "IO write over the bus reads back")

# ---- stepping
p = pc()
run("stepi")
check(pc() == p + 4, "stepi: one instruction (0x%08x -> 0x%08x)" % (p, pc()))
run("next")
line = gdb.find_pc_line(pc()).line
check(gdb.find_pc_line(pc()).symtab is not None, "next: stopped on a source line (line %d)" % line)
run("finish")
check(gdb.selected_frame().name() == "main", "finish: back in main")

# ---- register write: call bump with an argument of our own
run("continue")                                   # to the bump breakpoint
run("set $a0 = 0x1000")
check(val("$a0") == 0x1000, "register write: a0 reads back 0x1000")
run("finish")
check(val("table[0]") == mix(0x1000), "the program used it: table[0] = mix(0x1000) = 0x%08x" % mix(0x1000))

# ---- memory write while halted, seen by the program
run("set var poked = 0xC0FFEE")
check(val("poked") == 0xC0FFEE, "memory write: poked reads back")
run("continue")
run("finish")
check(val("copy") == 0xC0FFEE, "the program copied it: copy = 0x%x" % val("copy"))

# ---- hardware breakpoint (an execute trigger)
run("delete")
run("hbreak mix")
run("continue")
check(pc() == sym("mix"), "hardware breakpoint: stopped at mix")
run("delete")

# ---- watchpoints (load/store triggers, before the access)
run("watch watched")
w0 = val("watched")
out = run("continue")
check(val("watched") != w0 and (val("watched") & 7) == 7 and gdb.selected_frame().name() == "bump",
      "write watchpoint: stopped when watched changed (%d -> %d)" % (w0, val("watched")))
run("delete")
run("rwatch poked")
out = run("continue")
# the trigger halts before the load; GDB then steps over it and reports, like for the store
insn = run("x/i $pc - 4")
check(gdb.selected_frame().name() == "bump" and re.search(r"\sl[bhw]u?\s", insn) is not None,
      "read watchpoint: stopped in bump, right after a load (%s)" % insn.split(":", 1)[-1].strip())
run("delete")

# ---- halting a running core, and reading memory while it runs
run("monitor resume")
a = int(run("monitor mdw 0x%x" % sym("counter")).split()[-1], 16)
b = int(run("monitor mdw 0x%x" % sym("counter")).split()[-1], 16)
check(b > a, "memory read while running: counter went %d -> %d" % (a, b))
run("monitor halt")
run("flushregs")
check(gdb.selected_frame().name() in ("bump", "main", "mix"), "halt a running core (in %s)"
      % gdb.selected_frame().name())

# ---- control registers through abstract commands
dcsr = val("$dcsr")
check((dcsr >> 28) == 4 and (dcsr & 3) == 3, "dcsr: debug spec 0.13, M-mode (0x%08x)" % dcsr)
check(val("$misa") & (1 << 12), "misa has M")
run("set $mscratch = 0x5A5A5A5A")
check(val("$mscratch") == 0x5A5A5A5A, "CSR write: mscratch")

# ---- floating-point registers (only on a core built with the F extension: misa F): f0-f31
# through abstract commands (regno 0x1020-0x103f) and fcsr/frm/fflags as CSRs. The program is
# built without F, so FS is Off; the debugger reaches them anyway (the spec's rule for debug)
if val("$misa") & (1 << 5):
    def fraw(r):
        # GDB shows an f register as a float; "info registers" gives its raw bits too
        m = re.search(r"raw (0x[0-9a-f]+)", run("info registers " + r))
        return int(m.group(1), 16) if m else -1

    run("set $f7 = 3.1415927")               # pi as a float: 0x40490fdb
    run("set $f31 = -2.0")                   # 0xc0000000
    check(fraw("f7") == 0x40490fdb, "FP register write: f7 reads back (raw 0x%08x)" % fraw("f7"))
    check(fraw("f31") == 0xc0000000 and fraw("f0") != 0x40490fdb,
          "FP register write: f31 its own value, f0 untouched")
    run("set $fcsr = 0xe5")                  # frm 7, flags 00101
    check(val("$fcsr") == 0xe5 and val("$frm") == 7 and val("$fflags") == 5,
          "fcsr write: fcsr 0x%02x, frm %d, fflags %d" % (val("$fcsr"), val("$frm"), val("$fflags")))
    run("set $fflags = 0x1f")
    check(val("$fcsr") == 0xff, "fflags write keeps frm (fcsr 0x%02x)" % val("$fcsr"))
    run("set $fcsr = 0")
    check(fraw("f7") == 0x40490fdb, "f7 still holds its value after the CSR writes")

print("GDB TEST PASS (%d checks)" % checks)
sys.stdout.flush()
run("monitor resume")
gdb.execute("disconnect")
