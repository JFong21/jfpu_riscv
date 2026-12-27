#!/usr/bin/env bash
# riscv-vector-tests (https://github.com/chipsalliance/riscv-vector-tests, Apache-2.0) on the core
# built with the vector unit (docs/vector.md). Each test is self-checking: Spike's results are
# patched into it at build time, and it reports through tohost like riscv-tests.
#   tests/vec/rvv_suite.sh <sys_sim binary> <dir of built tests> [jobs] [extra tb_sys plusargs...]
# Building the tests needs Go, a patched Spike and the RISC-V gcc (not done here: ~1 h). At commit
# f76bff1, with the configs cut down to what Zve32x has (configs/v without the vf*/vmf*/vfw*/vfn*
# float files and the zv* crypto directories):
#   make -j8 VLEN=128 XLEN=32 MODE=machine INTEGER=1 CONFIGS=cfg32/ \
#        MARCH=rv32im_zve32x MABI=ilp32 VARCH=zvl128b SPIKE=<spike>
# -> out/v128x32machine/bin/stage2/ (1111 tests). The 64-bit element tests aren't generated for
# XLEN=32 (ELEN = XLEN); vtrap.S and vrand check that e64 traps.
set -u
SIM=$1; DIR=$2; JOBS=${3:-3}; shift 2; [ $# -gt 0 ] && shift
EXTRA="$*"
OUT=$(mktemp -d)
ls "$DIR" | xargs -P "$JOBS" -I{} sh -c \
    "timeout 300 '$SIM' +quiet +timeout=20000000 $EXTRA '$DIR/{}' > '$OUT/{}.log' 2>&1"
total=$(ls "$DIR" | wc -l)
pass=$(grep -l PASS "$OUT"/*.log | wc -l)
for f in "$OUT"/*.log; do grep -q PASS "$f" || echo "  FAIL  $(basename "$f" .log)"; done
echo "riscv-vector-tests: $pass / $total passed"
rm -rf "$OUT"
[ "$pass" -eq "$total" ]
