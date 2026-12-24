#!/usr/bin/env python3
"""Replays a branch trace through branch-predictor models, to size rv32i_btb.

The trace comes from a simulation built with +define+BP_TRACE (rv32i_datapath writes
bp_trace.txt: one line per retired branch or jump, then END <cycles> <retired>). For each
model it counts the wrong guesses; every one costs two bubbles, as does every taken branch
or jump without a predictor, so the cycles saved are 2 x (taken - wrong).

    python3 tools/bp_model.py bp_trace.txt [--poll PC ...]

--poll leaves out the taken branches at those pcs (hex) when it reports the saving, for
loops that only wait on hardware (a status poll): making those faster doesn't shorten
the run. See docs/branch_prediction.md.
"""
import argparse
import collections


def load(path):
    recs, end = [], None
    for line in open(path):
        t = line.split()
        if t[0] == "END":
            end = (int(t[1]), int(t[2]))
            continue
        # pc kind taken target rd rs1 [predicted redirected]
        recs.append((int(t[0], 16), t[1], int(t[2]), int(t[3], 16), int(t[4]), int(t[5])))
    return recs, end


def wrong_guesses(recs, entries, ras=0, bits=2, jalr=False):
    """Direct-mapped table of `entries` (0 = none) tagged by the whole pc, `bits`-bit
    counters, put in on a taken branch/jal, plus an optional return stack of depth `ras`."""
    table, stack, wrong = {}, [], 0
    top, mid = (1 << bits) - 1, 1 << (bits - 1)
    for pc, kind, taken, target, rd, rs1 in recs:
        actual = target if taken else pc + 4
        ret = kind == "R" and rd == 0 and rs1 == 1
        e = table.get((pc >> 2) % entries) if entries else None
        hit = e is not None and e[0] == pc
        if ras and ret:
            guess = stack[-1] if stack else pc + 4
        elif hit and (kind != "R" or jalr):
            guess = e[1] if (kind != "B" or e[2] >= mid) else pc + 4
        else:
            guess = pc + 4
        wrong += guess != actual
        if ras:
            if ret and stack:
                stack.pop()
            if rd == 1 and kind in "JR":
                stack.append(pc + 4)
                del stack[:-ras]
        if entries and (kind != "R" or jalr) and not (ras and ret):
            if hit:
                if kind == "B":
                    e[2] = min(top, e[2] + 1) if taken else max(0, e[2] - 1)
                if taken:
                    e[1] = target
            elif taken:
                table[(pc >> 2) % entries] = [pc, target, mid]
    return wrong


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace")
    ap.add_argument("--poll", nargs="*", default=[])
    a = ap.parse_args()
    recs, (cycles, retired) = load(a.trace)
    polls = {int(p, 16) for p in a.poll}
    n = collections.Counter((k, t) for _, k, t, *_ in recs)
    taken = sum(v for (k, t), v in n.items() if t)
    poll = sum(1 for pc, k, t, *_ in recs if t and pc in polls)
    print(f"{a.trace}: {cycles} cycles, {retired} retired, CPI {cycles / retired:.3f}")
    print(f"  branches taken {n['B', 1]}, not taken {n['B', 0]}, jal {n['J', 1]}, jalr {n['R', 1]}")
    print(f"  taken branches and jumps cost {2 * taken} cycles ({200 * taken / cycles:.1f}%),"
          f" {2 * poll} of them in status polls")
    for cfg in [dict(entries=8), dict(entries=16), dict(entries=32), dict(entries=64),
                dict(entries=32, bits=1), dict(entries=32, ras=4), dict(entries=0, ras=4)]:
        w = wrong_guesses(recs, **cfg)
        # a poll's branch is always guessed right once it is in the table, and none of that
        # shortens the run, so it comes off the saving
        saved = 2 * (taken - w - (poll if cfg["entries"] else 0))
        print(f"  {str(cfg):34s} wrong {w:8d}   saves ~{saved:8d} cycles ({100 * saved / cycles:4.1f}%)")


if __name__ == "__main__":
    main()
