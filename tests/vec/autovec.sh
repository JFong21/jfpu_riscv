#!/usr/bin/env bash
# tests/vec/autovec.c built by clang's loop vectorizer for Zve32x, run on tb_sys and, when
# Spike is there ($SPIKE or on PATH), on Spike too (docs/vector.md):
#   tests/vec/autovec.sh <sys_sim binary> [extra tb_sys plusargs...]
# Needs clang with the RISC-V target (apt clang); skipped, with a note, without it.
set -u
SIM=$1; shift
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
OUT=$ROOT/tests/build/vec
RISCV=${RISCV:-riscv64-unknown-elf-}
SPIKE=${SPIKE:-spike}
mkdir -p "$OUT"
if ! echo 'int x;' | clang --target=riscv32-unknown-elf -march=rv32im_zve32x -x c -c - -o /dev/null 2>/dev/null; then
    echo "  SKIP  autovec (no clang with the RISC-V target)"; exit 0
fi
clang --target=riscv32-unknown-elf -march=rv32im_zicsr_zve32x -mabi=ilp32 -O2 -ffreestanding -nostdlib \
    -fno-builtin -c "$HERE/autovec.c" -o "$OUT/autovec.o" || exit 1
${RISCV}gcc -march=rv32im_zve32x -mabi=ilp32 -nostdlib -nostartfiles -static -Wl,--no-warn-rwx-segments \
    -T"$ROOT/tests/sys/link.ld" "$OUT/autovec.o" -o "$OUT/autovec" || exit 1
n=$(${RISCV}objdump -d "$OUT/autovec" | grep -cP '\tv[a-z0-9]+\.[a-z.]+')
echo "  autovec: clang wrote $n vector instructions"
[ "$n" -gt 20 ] || { echo "  FAIL  autovec: the loops weren't vectorized"; exit 1; }
fail=0
if command -v "$SPIKE" > /dev/null; then
    timeout 120 "$SPIKE" --isa=rv32im_zicsr_zve32x_zvl128b "$OUT/autovec" \
        && echo "  PASS  autovec on Spike" || { echo "  FAIL  autovec on Spike"; fail=1; }
fi
"$SIM" +quiet "$@" "$OUT/autovec" || fail=1
exit $fail
