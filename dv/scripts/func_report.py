#!/usr/bin/env python3
"""Merge the functional coverage JSONs (build/coverage_<test>_<cfg>.json) and print a summary.

    func_report.py [--json out.json] build/coverage_*.json

Per memory config: every test's bins summed, then scored against that config's bin list.
Overall: the union of the four configs' bin lists, a bin counted hit if any config that
has it hit it. Config-only bins (stall:mem:*, fwd_wb:load ...) therefore need the
config they belong to in the run before they can close.
"""

import argparse
import collections
import json
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tb"))
from fcov import Coverage  # noqa: E402


def group(name):
    head = name.split(":")[0]
    if head in ("op", "raw", "squash", "ctrl", "pipe", "wb", "reset", "mem", "rd", "rs1", "rs2"):
        return head
    return "insn"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--json")
    a = ap.parse_args()

    per_cfg = collections.defaultdict(collections.Counter)
    tests = collections.defaultdict(set)
    illegal = []
    for f in a.files:
        m = re.search(r"coverage_(\w+?)_(i\dd\d)\.json$", f)
        if not m:
            continue
        with open(f) as fh:
            rep = json.load(fh)
        per_cfg[m.group(2)].update(rep["bins"])
        tests[m.group(2)].add(m.group(1))
        illegal += rep.get("illegal", [])

    out = {"configs": {}, "illegal": illegal}
    union_bins, union_hit = set(), set()
    print(f"{'config':8s} {'tests':28s} {'bins':>14s}")
    for cfg in sorted(per_cfg):
        allb = Coverage.all_bins(cfg)
        hit = [b for b in allb if per_cfg[cfg].get(b)]
        union_bins.update(allb)
        union_hit.update(hit)
        holes = [b for b in allb if not per_cfg[cfg].get(b)]
        out["configs"][cfg] = {"hit": len(hit), "total": len(allb), "holes": holes}
        print(f"{cfg:8s} {','.join(sorted(tests[cfg])):28s} {len(hit):>5d}/{len(allb):<5d}"
              f"{100.0 * len(hit) / len(allb):6.1f}%")

    g = collections.OrderedDict()
    for b in sorted(union_bins, key=lambda x: (group(x), x)):
        c = g.setdefault(group(b), [0, 0])
        c[1] += 1
        c[0] += b in union_hit
    print("\nall configs, by group:")
    for k, (h, t) in g.items():
        print(f"  {k:8s} {h:>5d}/{t:<5d}{100.0 * h / t:6.1f}%")
    h, t = len(union_hit), len(union_bins)
    print(f"  {'TOTAL':8s} {h:>5d}/{t:<5d}{100.0 * h / t:6.1f}%")
    holes = sorted(union_bins - union_hit)
    print(f"\n{len(holes)} holes: {holes or 'none'}")
    if illegal:
        print(f"ILLEGAL bins hit: {illegal}")
    out["total"] = {"hit": h, "total": t, "holes": holes,
                    "groups": {k: {"hit": x, "total": y} for k, (x, y) in g.items()}}
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(out, fh, indent=1)
    return 1 if illegal else 0


if __name__ == "__main__":
    sys.exit(main())
