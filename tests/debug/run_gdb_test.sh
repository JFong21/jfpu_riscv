#!/usr/bin/env bash
# Debug a running simulation with stock OpenOCD + GDB and check the results (docs/debug.md).
#   tests/debug/run_gdb_test.sh <elf> <simulation command...>
# The simulation must take +jtag=PORT (OpenOCD remote_bitbang) and keep running until OpenOCD
# quits. It is started with whatever program it was built with; the test loads <elf> itself.
# Needs openocd (0.12) and gdb-multiarch on PATH. Exit status 0 only if every check passed.
set -u
here=$(cd "$(dirname "$0")" && pwd)
elf=$1; shift
port=${JTAG_PORT:-$((20000 + RANDOM % 20000))}
gport=$((port + 1))
log=${LOG_DIR:-/tmp}/gdbtest.$$
mkdir -p "$log"

"$@" +jtag=$port > "$log/sim.log" 2>&1 &
sim=$!
sleep 0.5
JTAG_PORT=$port GDB_PORT=$gport openocd -f "$here/openocd.cfg" > "$log/openocd.log" 2>&1 &
ocd=$!
for _ in $(seq 1 600); do
    grep -q "Listening on port $gport" "$log/openocd.log" 2>/dev/null && break
    kill -0 $ocd 2>/dev/null || break
    sleep 0.2
done
GDB_PORT=$gport timeout ${GDB_TIMEOUT:-900} gdb-multiarch -nx -batch -x "$here/gdb_test.py" "$elf" 2>&1 | tee "$log/gdb.log"
rc=1
grep -q "GDB TEST PASS" "$log/gdb.log" && rc=0
kill $ocd 2>/dev/null; sleep 0.5; kill $sim 2>/dev/null
wait 2>/dev/null
[ $rc -eq 0 ] || { echo "--- openocd.log (tail)"; tail -20 "$log/openocd.log"; echo "logs in $log"; }
exit $rc
