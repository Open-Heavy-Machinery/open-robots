#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# The base moves because its drives are commanded over CAN.
#   tests/base_check.sh <build dir>               in memory: graded, and the same twice
#   tests/base_check.sh <build dir> <interface>   on a bus, in real time, the controller in another process
# Needs the virtual environment.
set -euo pipefail
build=$1 can=${2:-}
s=scenarios/mecanum4
out=$(mktemp -d)
trap 'kill $(jobs -p) 2>/dev/null || true; rm -rf "$out"' EXIT

if [[ -z $can ]]; then
    for name in axes estop; do
        for run in 1 2; do
            "$build/mecanum4-sim" --scenario $s/$name.csv --criteria $s/$name.accept.csv \
                --trace "$out/$name.$run.csv" --frames "$out/$name.$run.frames.csv" > "$out/$name.$run.txt" &
            pids[$run]=$!
        done
        ok=1
        for run in 1 2; do wait "${pids[$run]}" || ok=0; done
        echo "== $name"; cat "$out/$name.1.txt"
        [[ $ok == 1 ]] || { echo "FAIL: $name"; exit 1; }
        cmp "$out/$name.1.csv" "$out/$name.2.csv"
        cmp "$out/$name.1.frames.csv" "$out/$name.2.frames.csv"
        echo "two runs identical, trace $(md5sum < "$out/$name.1.csv" | cut -c1-32), frames $(md5sum < "$out/$name.1.frames.csv" | cut -c1-32)"
    done
else
    "$build/mecanum4-control" "$can" --scenario $s/axes.csv > "$out/control" &
    sleep 0.2
    status=0
    "$build/mecanum4-sim" --can "$can" --scenario $s/axes.csv --criteria $s/axes.accept.csv || status=$?
    cat "$out/control"
    exit "$status"
fi
