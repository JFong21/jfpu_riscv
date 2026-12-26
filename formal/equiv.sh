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
# unproven. A port the gate has and the gold lacks is cut off (an input tied to 0).
# ~2 min for the default core on one core, ~10 with caches and debug.
set -euo pipefail
BASE=$1; shift
ROOT=$(cd "$(dirname "$0")/.." && pwd)
W=$(mktemp -d)
[ -n "${KEEP:-}" ] && echo "work dir: $W" || trap 'rm -rf "$W"' EXIT
mkdir "$W/gold" "$W/gate"
git -C "$ROOT" archive "$BASE" rtl rv32i_core.f tests/hand_asm | tar -x -C "$W/gold"
(cd "$ROOT" && tar -c rtl rv32i_core.f tests/hand_asm) | tar -x -C "$W/gate"
P="-G IMEM_WORDS=16 -G DMEM_WORDS=16 -G IMEM_HEXFILE=\"\" -G DMEM_HEXFILE=\"\" $*"
synth() { # synth <dir> [extra yosys commands run on rv32i_core before proc]
    (cd "$W/$1" && yowasp-yosys -q -p "read_slang -j 1 $(tr '\n' ' ' < rv32i_core.f) --top rv32i_core $P; \
        cd rv32i_core; ${2:-} cd; proc; flatten; opt_clean; rename rv32i_core $1; write_rtlil ../$1.il")
}
# Port names and directions of a written design: "name dir".
ports() { sed -nE 's/^ *wire (width [0-9]+ )?(input|output) [0-9]+ [^ ]+( +# +\\(.*)|)$/\4 \2/p' "$1" | sort; }
synth gold; synth gate
# Ports the gate has and the gold lacks (a new feature's): inputs are tied to 0, outputs dropped.
TIE=""
while read -r name dir; do
    [ -z "$name" ] && continue
    TIE="$TIE delete -port w:$name;"
    [ "$dir" = input ] && TIE="$TIE connect -set $name 0;"
done < <(join -v 2 <(ports "$W/gold.il") <(ports "$W/gate.il"))
if [ -n "$TIE" ]; then echo "new ports in gate:$TIE"; synth gate "$TIE"; fi
cd "$W"
# the single-issue datapath sits in a generate block since the dual-issue option (g_single.dp, was
# dp): the same names on both sides, so commits from before and after compare
sed -i "s/g_single\.dp\./dp./g" gold.il gate.il
yowasp-yosys -q -l eq.log -p "read_rtlil gold.il; read_rtlil gate.il; async2sync; opt -fast; memory; opt_clean; \
    equiv_make gold gate equiv; hierarchy -top equiv; equiv_simple -seq 3; equiv_induct -seq 3; equiv_status" > /dev/null
grep -A2 "EQUIV_STATUS" eq.log | tail -1 || true
grep -E "^ *Found [0-9]+ \\\$equiv cells|unproven" eq.log | tail -3
! grep -q "Found a total of [0-9]* unproven" eq.log
