#!/usr/bin/env python3
"""Merge Verilator coverage.dat files and summarise line / toggle / branch coverage per RTL file.

    cov_report.py [--waivers dv/coverage_waivers.txt] [--json out.json] [--holes] a.dat b.dat ...

Only points in rtl/*.sv count; the cocotb toplevel and Verilator's own files are left out.
A point is identified by (file, line, column, page, comment) so the same RTL line
seen through different hierarchies (rv32i_base_mem is instanced twice) merges into
one point, hit if any instance hit it.

Waivers: one per line, `<file>:<line|*> <page> <comment-regex>  # why`, where page is
v_line, v_branch or v_toggle and the regex is searched in the point's comment (for a
toggle point, the signal and bit, e.g. `if_id_q.pc[1]`).
A waived point is taken out of the denominator and listed separately, so the
report never quietly claims more than was measured.
"""

import argparse
import collections
import json
import os
import re
import sys

KEY_RE = re.compile(r"\x01([^\x02]*)\x02([^\x01]*)")


def parse(path):
    pts = {}
    with open(path, encoding="latin-1") as f:
        for line in f:
            if not line.startswith("C '"):
                continue
            body, _, count = line.rstrip("\n").rpartition("' ")
            kv = dict(KEY_RE.findall(body[3:]))
            yield kv, int(count)


def load(paths):
    pts = collections.defaultdict(int)
    for p in paths:
        for kv, n in parse(p):
            f = kv.get("f", "")
            if "/rtl/" not in f and not f.startswith("rtl/"):
                continue
            page = kv.get("page", "").split("/")[0]       # v_line, v_toggle, v_branch, v_user
            key = (os.path.basename(f), int(kv.get("l", 0)), kv.get("n", ""),
                   page, kv.get("o", ""))
            pts[key] = max(pts[key], 0) + n
    return pts


def load_waivers(path):
    out = []
    if not path or not os.path.exists(path):
        return out
    with open(path) as f:
        for raw in f:
            line = raw.split("#", 1)
            why = line[1].strip() if len(line) > 1 else ""
            line = line[0].strip()
            if not line:
                continue
            parts = line.split(None, 2)
            loc, page = parts[0], parts[1] if len(parts) > 1 else ""
            sub = parts[2] if len(parts) > 2 else ""
            fname, _, ln = loc.partition(":")
            out.append((fname, ln, page, sub, why))
    return out


def waived(key, waivers):
    f, l, _, page, comment = key
    for wf, wl, wp, ws, why in waivers:
        if wf != f:
            continue
        if wl not in ("", "*") and int(wl) != l:
            continue
        if wp and not page.startswith(wp):
            continue
        if ws and not re.search(ws, comment):
            continue
        return why or "waived"
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dat", nargs="+")
    ap.add_argument("--waivers")
    ap.add_argument("--json")
    ap.add_argument("--holes", action="store_true", help="list every uncovered point")
    a = ap.parse_args()

    pts = load(a.dat)
    waivers = load_waivers(a.waivers)
    per = collections.defaultdict(lambda: collections.Counter())
    holes, waived_pts = [], []
    for key, n in sorted(pts.items()):
        f, l, _, page, comment = key
        w = waived(key, waivers) if n == 0 else None
        if w:
            waived_pts.append((key, w))
            continue
        per[(f, page)]["total"] += 1
        if n:
            per[(f, page)]["hit"] += 1
        else:
            holes.append(key)

    pages = sorted({p for _, p in per})
    files = sorted({f for f, _ in per})
    tot = collections.defaultdict(collections.Counter)
    print(f"{'file':28s}" + "".join(f"{p[2:]:>18s}" for p in pages))
    for f in files:
        row = f"{f:28s}"
        for p in pages:
            c = per.get((f, p))
            if not c:
                row += f"{'-':>18s}"
                continue
            tot[p]["hit"] += c["hit"]
            tot[p]["total"] += c["total"]
            row += f"{c['hit']:>7d}/{c['total']:<5d}{100.0 * c['hit'] / c['total']:5.1f}%"
        print(row)
    row = f"{'TOTAL':28s}"
    summary = {}
    for p in pages:
        h, t = tot[p]["hit"], tot[p]["total"]
        summary[p[2:]] = {"hit": h, "total": t, "percent": round(100.0 * h / t, 2) if t else 100.0}
        row += f"{h:>7d}/{t:<5d}{100.0 * h / t:5.1f}%"
    print(row)
    print(f"{len(waived_pts)} points waived, {len(holes)} holes")
    if a.holes:
        for f, l, col, page, comment in holes:
            print(f"  HOLE {f}:{l} {page} {comment}")
        for (f, l, col, page, comment), why in waived_pts:
            print(f"  WAIVED {f}:{l} {page} {comment}  -- {why}")
    if a.json:
        with open(a.json, "w") as fo:
            json.dump({"summary": summary,
                       "holes": [f"{f}:{l} {p} {c}" for f, l, _, p, c in holes],
                       "waived": [f"{k[0]}:{k[1]} {k[3]} {k[4]} -- {w}" for k, w in waived_pts]},
                      fo, indent=1)


if __name__ == "__main__":
    sys.exit(main())
