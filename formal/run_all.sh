#!/usr/bin/env bash
# every task in isa.sby, N at a time, then a summary. ./run_all.sh [jobs]
cd "$(dirname "$0")"
jobs=${1:-4}
tasks=$(sed -n '/^\[tasks\]/,/^\[/p' isa.sby | grep -vE '^\[|^$' | awk '{print $1}')
printf '%s\n' $tasks | xargs -P "$jobs" -I{} sh -c 'sby -f isa.sby {} > /dev/null 2>&1; r=$(grep -o "DONE ([A-Z]*" isa_{}/logfile.txt | tail -1 | cut -c7-); echo "$r {}"' | sort -k2 | tee results.txt
! grep -qv '^PASS' results.txt
