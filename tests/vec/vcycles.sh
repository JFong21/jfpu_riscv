#!/usr/bin/env bash
# The cycle table of docs/vector.md: each instruction 8 times back to back between two rdcycle,
# on tb_sys (warm caches: each block runs twice, the second run counts).
#   tests/vec/vcycles.sh <sys_sim binary (a V_EXT = 1 build)> [extra tb_sys plusargs...]
set -e
SIM=$1; shift
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
OUT=$ROOT/tests/build/vcycles; mkdir -p $OUT
RISCV=${RISCV:-riscv64-unknown-elf-}
# name | vsetvli operands | instruction
ROWS=(
"vsetvli|e32,m1|vsetvli t3, a0, e32, m1, ta, ma"
"vadd e32 m1 (vl 4)|e32,m1|vadd.vv v8, v16, v24"
"vadd e32 m2 (vl 8)|e32,m2|vadd.vv v8, v16, v24"
"vadd e32 m4 (vl 16)|e32,m4|vadd.vv v8, v16, v24"
"vadd e32 m8 (vl 32)|e32,m8|vadd.vv v8, v16, v24"
"vadd e8 m1 (vl 16)|e8,m1|vadd.vv v8, v16, v24"
"vadd e8 m8 (vl 128)|e8,m8|vadd.vv v8, v16, v24"
"vwmacc.vx e16 (vl 8)|e16,m1|vwmacc.vx v8, a1, v16"
"vwmacc.vx e16 (vl 16)|e16,m2|vwmacc.vx v8, a1, v16"
"vwmacc.vx e16 (vl 32)|e16,m4|vwmacc.vx v8, a1, v16"
"vredsum.vs e32 m8|e32,m8|vredsum.vs v1, v16, v2"
"vle8.v 16 bytes|e8,m1|vle8.v v8, (s1)"
"vle16.v 32 bytes|e16,m2|vle16.v v8, (s1)"
"vle32.v m8 (128 bytes)|e32,m8|vle32.v v8, (s1)"
"vse32.v m8|e32,m8|vse32.v v8, (s1)"
"vlse32.v m4 (16 elements)|e32,m4|vlse32.v v8, (s1), s2"
"vdivu.vv e32 m1 (vl 4)|e32,m1|vdivu.vv v8, v16, v24"
"vslideup.vi e32 m1 (vl 4)|e32,m1|vslideup.vi v8, v16, 1"
)
S=$OUT/vcycles.S
{
cat <<'H'
    .section .text.init
    .globl _start
_start:
    li t0, 0x600            # VS = Dirty (mstatus.VS)
    csrs mstatus, t0
    li a0, -1               # avl = VLMAX
    li a1, 3
    la s1, buf
    li s2, 8
    la s3, results
H
for r in "${ROWS[@]}"; do
    IFS='|' read -r name vt ins <<< "$r"
    cat <<B
    li s4, 2
1:  vsetvli t3, a0, ${vt%%,*}, ${vt##*,}, ta, ma
    rdcycle t1
    .rept 8
    $ins
    .endr
    vsetvli t3, a0, ${vt%%,*}, ${vt##*,}, ta, ma
    rdcycle t2
    addi s4, s4, -1
    bnez s4, 1b
    sub t2, t2, t1
    sw t2, 0(s3)
    addi s3, s3, 4
B
done
cat <<'T'
    fence.i
    li t0, 1
    la t1, tohost
    sw t0, 0(t1)
1:  j 1b
    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0
    .data
    .align 6
buf: .zero 1024
    .globl begin_signature
begin_signature:
results: .zero 128
    .globl end_signature
end_signature:
T
} > $S
${RISCV}gcc -march=rv32im_zicsr_zifencei_zve32x -mabi=ilp32 -static -nostdlib -nostartfiles \
    -Wl,--no-warn-rwx-segments -T"$ROOT/tests/sys/link.ld" $S -o $OUT/vcycles
$SIM +quiet +signature=$OUT/vcycles.sig "$@" $OUT/vcycles > $OUT/vcycles.log
k=0
# each count is 8 instructions plus one vsetvli (which waits for the last one) and a rdcycle
for r in "${ROWS[@]}"; do
    k=$((k + 1))
    v=$((16#$(sed -n ${k}p $OUT/vcycles.sig)))
    printf "  %-28s %6.1f\n" "${r%%|*}" "$(echo "$v / 8" | bc -l)"
done
