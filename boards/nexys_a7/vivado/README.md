# Vivado build for the Nexys A7-100T demo

Non-project flow, driven by Tcl. There's deliberately no `.xpr` checked in: a project
file pins absolute paths and filenames, and this repo just renamed every one of them.

## Build

```sh
make blink                                          # the program image, in WSL
```
then from Windows, in the repo root:
```
vivado -mode batch -source boards/nexys_a7/vivado/build.tcl
```

Reports, checkpoints and `board_top.bit` land in `build/` next to this file. The run
prints WNS and the block RAM count at the end.

LUTRAM instead of block RAM, for comparison:

```
vivado -mode batch -source boards/nexys_a7/vivado/build.tcl -tclargs -imem_sync 0 -dmem_sync 0
```

## Program

Board on, JP1 on JTAG, USB in the PROG port:

```
vivado -mode batch -source boards/nexys_a7/vivado/program.tcl
```

## What to check in the log

| look for | why |
|---|---|
| `Synth 8-3876 ... read successfully` | `$readmemh` found `blink.hex`. If it didn't, memory is all zeros and the board does nothing |
| `block RAMs : 2` in the summary | the memories inferred as BRAM. `0` means they went to LUTs |
| `WNS` | negative means it missed 100 MHz - see below |

## If timing fails

The core's own worst path is the EX-stage branch resolution feeding the ID/EX flush.
It missed by 0.195 ns with LUTRAM before the dedicated branch comparator went in, and
the block RAM configuration has never been measured.

The cheap fix is a slower clock: add a Clocking Wizard in `board_top`, feed its output
to `rv32i_core`, and hold reset until `locked`. 50 MHz leaves plenty of margin. Keep
the `create_clock` in the `.xdc` at 10 ns - it describes the board crystal, and
relaxing it only hides the problem.

## GUI instead

If you'd rather click: **Tools > Run Tcl Script** on `build.tcl` from an open Vivado,
or create an RTL project and add the files in `rv32i_core.f` plus `gpio.sv`,
`board_top.sv` and the `.xdc`, with `board_top` as top. The script is less trouble,
and it can't drift from the filelist.
