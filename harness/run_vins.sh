#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# [vins-fusion-imx95] x86 run harness for the standalone no-ROS VINS-Fusion driver.
# Captures: wall time, Max RSS, overall CPU%, per-thread CPU (top -H), solve-time stats
# (driver stderr), and optionally perf stat (IPC, cache-misses, branch-misses).
#
# Usage: run_vins.sh <label> <config.yaml> <mav0_dir> [n_frames] [perf]
set -u
BIN=~/Documents/GitHub/vins-fusion-imx95/standalone/build/vins_euroc
RES=~/Documents/GitHub/vins-fusion-imx95/results
mkdir -p "$RES"
LABEL="$1"; CFG="$2"; SEQ="$3"; N="${4:-0}"; USEPERF="${5:-}"
OUT="$RES/$LABEL"
WORK="$RES/$LABEL.work"; mkdir -p "$WORK"; cd "$WORK"
echo "[harness] label=$LABEL frames=${N:-all} perf=$USEPERF"

CMD=(/usr/bin/time -v "$BIN" "$CFG" "$SEQ" "$N")
if [ "$USEPERF" = "perf" ]; then
  CMD=(/usr/bin/time -v perf stat -d -d -o "$OUT.perf.txt" -- "$BIN" "$CFG" "$SEQ" "$N")
fi

"${CMD[@]}" > "$OUT.stdout.log" 2> "$OUT.stderr.log" &
HPID=$!
sleep 3
TARGET=$(pgrep -P "$HPID" -f vins_euroc | head -1); [ -z "$TARGET" ] && TARGET=$(pgrep -f vins_euroc | head -1)
echo "[harness] target pid=$TARGET"
( while kill -0 "$TARGET" 2>/dev/null; do
    top -H -b -n1 -p "$TARGET" 2>/dev/null | awk 'NR>7 && $9!="" {print $1, $9, $12}'
    echo "---tick---"; sleep 1
  done ) > "$OUT.threads.log" 2>/dev/null &
SAMPLER=$!
wait "$HPID"; RC=$?
kill "$SAMPLER" 2>/dev/null
echo "[harness] run exit=$RC; outputs: $OUT.*"
echo "[harness] solve stats:"; grep -E "frames=|effective_fps|solve_|optimizations=|final_pathlen" "$OUT.stderr.log" | tail -10
