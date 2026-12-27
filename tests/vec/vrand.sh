#!/usr/bin/env bash
# Random vector programs (tests/vec/vrand.py) on tb_sys against Spike (docs/vector.md):
#   tests/vec/vrand.sh <sys_sim binary> <first seed> <count> [extra tb_sys plusargs...]
# Each seed: generate, assemble, run on Spike and on tb_sys, compare the signatures (data area,
# trap log, scalar results, all vector registers, vector CSRs). Needs Spike on PATH or in
# $SPIKE (riscv-isa-sim built with Zve32x). Failing seeds are kept in tests/build/vrand/.
set -u
# (assembled as Zve64x so that the 64-bit encodings, which must trap, can be written)
SIM=$1; FIRST=$2; COUNT=$3; shift 3
EXTRA=("$@")
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
OUT=$ROOT/tests/build/vrand
SPIKE=${SPIKE:-spike}
RISCV=${RISCV:-riscv64-unknown-elf-}
mkdir -p "$OUT"
pass=0; fail=0; failed=()
for ((s = FIRST; s < FIRST + COUNT; s++)); do
    b=$OUT/vrand-$s
    python3 "$HERE/vrand.py" $s $b.S --n ${VRAND_N:-300} || exit 1
    ${RISCV}gcc -march=rv32im_zicsr_zifencei_zve64x -mabi=ilp32 -static -nostdlib -nostartfiles \
        -Wl,--no-warn-rwx-segments -T"$ROOT/tests/sys/link.ld" $b.S -o $b || exit 1
    timeout 120 $SPIKE --isa=rv32im_zicsr_zifencei_zve32x_zvl128b +signature=$b.spike \
        +signature-granularity=4 $b > /dev/null 2>&1 || { echo "  spike failed on seed $s"; exit 1; }
    timeout 600 $SIM +quiet +timeout=20000000 +signature=$b.core "${EXTRA[@]}" $b > $b.log 2>&1
    if grep -q PASS $b.log && cmp -s $b.spike $b.core; then
        pass=$((pass + 1)); rm -f $b $b.S $b.spike $b.core $b.log
    else
        fail=$((fail + 1)); failed+=($s)
        echo "  FAIL  vrand seed $s ($(tail -1 $b.log | sed 's/^ *//'))"
    fi
done
echo "vrand: $pass passed, $fail failed${failed:+ (seeds ${failed[*]})}"
[ $fail -eq 0 ]
