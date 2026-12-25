#!/usr/bin/env bash
# riscv-tests (https://github.com/riscv-software-src/riscv-tests, BSD licence) on the core built
# for an operating system (make sys-test, docs/mmu.md). Fetched at a fixed commit into
# tests/build/riscv-tests (not kept in this repo), built for rv32, and each one run on tb_sys:
#   p  environment: bare machine, the test runs in M (rv32mi), S (rv32si) or U mode
#   v  environment: the test runs in U mode under Sv32 paging, with a small S-mode kernel that
#      maps pages on demand (and sets A/D bits on the page faults this core takes for them)
# usage: tests/sys/riscv_tests.sh <sys_sim binary> [extra tb_sys plusargs...]
# RVF=1 (the core built with F_EXT=1, make sys-ftest) adds the rv32uf suite, p and v, and
# builds everything with F (the test environments then save and enable the F state)
set -u
SIM=$1; shift
EXTRA=("$@")
COMMIT=d11abcf43810c3f3abcb3e033d4b7de165cd07e7
ENV_COMMIT=6de71edb142be36319e380ce782c3d1830c65d68
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
SRC=$ROOT/tests/build/riscv-tests
OUT=$ROOT/tests/build/rvtests
RISCV=${RISCV:-riscv64-unknown-elf-}

if [ ! -d "$SRC/.git" ] || [ "$(git -C "$SRC" rev-parse HEAD)" != "$COMMIT" ]; then
    rm -rf "$SRC"
    git clone -q https://github.com/riscv-software-src/riscv-tests.git "$SRC" || exit 1
    git -C "$SRC" checkout -q $COMMIT || exit 1
    git -C "$SRC" submodule -q update --init env || exit 1
    git -C "$SRC/env" checkout -q $ENV_COMMIT || exit 1
fi
mkdir -p "$OUT"

# the v environment's C wants string.h: picolibc's headers (apt picolibc-riscv64-unknown-elf)
PICO=/usr/lib/picolibc/riscv64-unknown-elf/include/release
VINC=""; [ -d $PICO ] && VINC="-isystem $PICO"

# not run, by design: ma_data needs misaligned loads/stores done in hardware (this core traps
# them); breakpoint needs triggers an M-mode program can arm (this core's belong to the
# debugger, docs/debug.md); pmpaddr needs PMP entries (there are none: the CSRs read 0)
SKIP=" rv32ui-ma_data rv32mi-breakpoint rv32mi-pmpaddr "

ARCH=rv32ima; [ "${RVF:-0}" = 1 ] && ARCH=rv32imaf
OPTS="-march=${ARCH}_zicsr_zifencei -mabi=ilp32 -static -mcmodel=medany -fvisibility=hidden -nostdlib -nostartfiles -Wl,--no-warn-rwx-segments"
I=$SRC/isa
build_p() {  # suite name
    [ -f "$OUT/$1-p-$2" ] && [ "$OUT/$1-p-$2" -nt "$I/$1/$2.S" ] && return 0
    ${RISCV}gcc $OPTS -I$SRC/env/p -I$I/macros/scalar -T$SRC/env/p/link.ld $I/$1/$2.S -o "$OUT/$1-p-$2"
}
build_v() {
    [ -f "$OUT/$1-v-$2" ] && [ "$OUT/$1-v-$2" -nt "$I/$1/$2.S" ] && return 0
    # vm.c holds one fssr only to compare an illegal opcode against;
    # it assembles with F but never runs on this core (no FP code is generated).
    ${RISCV}gcc ${OPTS/rv32ima_/rv32imaf_} $VINC -DENTROPY=0x$(echo "$1-v-$2" | md5sum | cut -c 1-7) -std=gnu99 -O2 \
        -I$SRC/env/v -I$I/macros/scalar -T$SRC/env/v/link.ld \
        $SRC/env/v/entry.S $SRC/env/v/*.c $I/$1/$2.S -o "$OUT/$1-v-$2"
}
tests_of() {  # the suite's list from its Makefrag
    sed -n "/^$1_sc_tests *=/,/^\$/p" "$I/$1/Makefrag" | tr -d '\\' | tr ' \t' '\n\n' |
        grep -v -e '=' -e '^$' -e "_sc_tests"
}

pass=0; fail=0; failed=()
run() {
    if "$SIM" +quiet "${EXTRA[@]}" "$OUT/$1"; then pass=$((pass+1)); else fail=$((fail+1)); failed+=("$1"); fi
}
FSUITE=""; [ "${RVF:-0}" = 1 ] && FSUITE=rv32uf
for suite in rv32ui rv32um rv32ua $FSUITE rv32mi rv32si; do
    for t in $(tests_of $suite); do
        [[ "$SKIP" == *" $suite-$t "* ]] && continue
        build_p $suite $t || { fail=$((fail+1)); failed+=("$suite-p-$t (build)"); continue; }
        run $suite-p-$t
    done
done
for suite in rv32ui rv32um rv32ua $FSUITE; do
    for t in $(tests_of $suite); do
        [[ "$SKIP" == *" $suite-$t "* ]] && continue
        build_v $suite $t || { fail=$((fail+1)); failed+=("$suite-v-$t (build)"); continue; }
        run $suite-v-$t
    done
done
# this repository's own directed tests (tests/sys/*.S)
HERE=$(cd "$(dirname "$0")" && pwd)
for src in "$HERE"/*.S; do
    t=sys-$(basename "$src" .S)
    ${RISCV}gcc $OPTS -T"$HERE/link.ld" "$src" -o "$OUT/$t" || { fail=$((fail+1)); failed+=("$t (build)"); continue; }
    run $t
done
echo
echo "=== riscv-tests results: $pass passed, $fail failed ==="
for f in "${failed[@]+"${failed[@]}"}"; do echo "  failed: $f"; done
[ $fail -eq 0 ]
