# Sweep the four memory configs through OOC synthesis and print reg2reg timing.
# Run from the repo root under Windows: bash scripts/ooc_sweep.sh
# IMPL=1 bash scripts/ooc_sweep.sh also places and routes each one (scripts/ooc_impl.tcl)
VIVADO="J:/Xilinx/Vivado/2023.2/bin/vivado.bat"
for cfg in 00 01 10 11; do
    i=${cfg%?}; d=${cfg#?}
    "$VIVADO" -mode batch -notrace -source scripts/ooc_synth.tcl \
        -tclargs -imem_sync $i -dmem_sync $d > build/ooc_i${i}d${d}.txt 2>&1
    rm -rf build/ooc_i${i}d${d}; cp -r build/ooc build/ooc_i${i}d${d}
    echo "=== IMEM_SYNC=$i DMEM_SYNC=$d ==="
    grep -E "WNS reg2reg|Fmax reg2reg|block RAMs|LUTs  " build/ooc_i${i}d${d}.txt
    if [ "$IMPL" = 1 ]; then
        "$VIVADO" -mode batch -notrace -source scripts/ooc_impl.tcl \
            -tclargs build/ooc_i${i}d${d} > build/ooc_i${i}d${d}_impl.txt 2>&1
        grep "### route" build/ooc_i${i}d${d}_impl.txt
    fi
done
