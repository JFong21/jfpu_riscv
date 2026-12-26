#!/usr/bin/env bash
# every task in isa.sby, N at a time, then a summary. ./run_all.sh [jobs] [sby]
#   ./run_all.sh 4 dual     the dual-issue core's tasks (dual.sby), results in results_dual.txt
cd "$(dirname "$0")"
jobs=${1:-4}
s=${2:-isa}
out=results.txt; [ "$s" = isa ] || out=results_$s.txt
tasks=$(sed -n '/^\[tasks\]/,/^\[/p' $s.sby | grep -vE '^\[|^$|^#' | awk '{print $1}')
printf '%s\n' $tasks | S=$s xargs -P "$jobs" -I{} sh -c 'rm -rf ${S}_{}; if sby -f $S.sby {} > /dev/null 2>&1; then r=PASS; else r=$(grep -o "DONE ([A-Z]*" ${S}_{}/logfile.txt 2>/dev/null | tail -1 | cut -c7-); [ -n "$r" ] && [ "$r" != PASS ] || r=ERROR; fi; echo "$r {}"' | sort -k2 | tee $out
! grep -qv '^PASS' $out
