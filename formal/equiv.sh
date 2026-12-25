#!/usr/bin/env bash
# Is the core at the working tree logically the same as at another commit? A Yosys
# equivalence check (equiv_make / equiv_simple / equiv_induct) of rv32i_core, flattened, for one
# set of parameters. Used to show that a change for one build (MMU=1, say) leaves the others
# exactly as they were. The memories are cut to 16 words so they can be mapped to flops and
# matched too (equiv_induct can't reason about memory cells); nothing else depends on their size.
#   formal/equiv.sh <commit> [-G NAME=VALUE ...]
#   formal/equiv.sh origin/master                                 # the default core
#   formal/equiv.sh origin/master -G IMEM_SYNC=1 -G DMEM_SYNC=1 -G ICACHE_SETS=4 -G DCACHE_SETS=4 -G DEBUG=1
# Needs yowasp-yosys (formal/README.md). Prints the equiv_status summary; exit 1 if any point is
# unproven. ~2 min for the default core on one core, ~10 with caches and debug.
set -euo pipefail
BASE=$1; shift
ROOT=$(cd "$(dirname "$0")/.." && pwd)
W=$(mktemp -d)
[ -n "${KEEP:-}" ] && echo "work dir: $W" || trap 'rm -rf "$W"' EXIT
mkdir "$W/gold" "$W/gate"
git -C "$ROOT" archive "$BASE" rtl rv32i_core.f tests/hand_asm | tar -x -C "$W/gold"
(cd "$ROOT" && tar -c rtl rv32i_core.f tests/hand_asm) | tar -x -C "$W/gate"
P="-G IMEM_WORDS=16 -G DMEM_WORDS=16 -G IMEM_HEXFILE=\"\" -G DMEM_HEXFILE=\"\" $*"
for d in gold gate; do
    (cd "$W/$d" && yowasp-yosys -q -p "read_slang -j 1 $(tr '\n' ' ' < rv32i_core.f) --top rv32i_core $P; \
        proc; flatten; opt_clean; rename rv32i_core $d; write_rtlil ../$d.il")
done
cd "$W"
yowasp-yosys -q -l eq.log -p "read_rtlil gold.il; read_rtlil gate.il; async2sync; opt -fast; memory; opt_clean; \
    equiv_make gold gate equiv; hierarchy -top equiv; equiv_simple -seq 3; equiv_induct -seq 3; equiv_status" > /dev/null
grep -A2 "EQUIV_STATUS" eq.log | tail -1 || true
grep -E "^ *Found [0-9]+ \\\$equiv cells|unproven" eq.log | tail -3
! grep -q "Found a total of [0-9]* unproven" eq.log
