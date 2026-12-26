#!/usr/bin/env bash
# Berkeley SoftFloat 3 and TestFloat 3 (John Hauser, BSD licence), the reference the F extension
# is checked against (tb/tb_rv32i_fpu.cpp, docs/f_extension.md). Fetched at fixed commits into
# tests/build/ (not kept in this repo) and built with the RISC-V specialization: canonical NaNs,
# RISC-V's integer results for NaN and overflow, tininess after rounding.
# usage: tools/softfloat.sh        (idempotent; prints nothing when already built)
set -eu
ROOT=$(cd "$(dirname "$0")/.." && pwd)
B=$ROOT/tests/build
SF_COMMIT=c7108fe3ed4138751b141840b1cc359af0f1d445
TF_COMMIT=5dc488743ce3a2a39eb405a061e6b3696a945ac8
mkdir -p "$B"
fetch() {  # dir url commit
    if [ ! -d "$B/$1/.git" ] || [ "$(git -C "$B/$1" rev-parse HEAD)" != "$3" ]; then
        rm -rf "$B/$1"
        git clone -q "$2" "$B/$1"
        git -C "$B/$1" checkout -q "$3"
    fi
}
fetch softfloat https://github.com/ucb-bar/berkeley-softfloat-3.git $SF_COMMIT
fetch testfloat https://github.com/ucb-bar/berkeley-testfloat-3.git $TF_COMMIT
SFB=$B/softfloat/build/Linux-x86_64-GCC
TFB=$B/testfloat/build/Linux-x86_64-GCC
[ -f "$SFB/softfloat.a" ] || make -s -C "$SFB" -j4 SPECIALIZE_TYPE=RISCV > /dev/null
[ -x "$TFB/testfloat_gen" ] || make -s -C "$TFB" -j4 SPECIALIZE_TYPE=RISCV SOFTFLOAT_DIR=$B/softfloat > /dev/null
exit 0
