#!/usr/bin/env bash
# KISS-SLAM and KISS-ICP on one complete NCLT sequence, with the authors' command line tools.
# Environment: DATA (default /data), OUT (/out), SEQ (2012-01-08), LIMIT (seconds per method, 14400),
# STRICT (1: exit code 0 only if every criterion is met, see evaluate.py).
set -euo pipefail
DATA=${DATA:-/data}
OUT=${OUT:-/out}
SEQ=${SEQ:-2012-01-08}
LIMIT=${LIMIT:-14400}
HERE=$(cd "$(dirname "$0")" && pwd)

if [ ! -d "$DATA/$SEQ/velodyne_sync" ]; then
    echo "[demo] no data in $DATA: run python3 docker/fetch_data.py <data> first"
    exit 1
fi

run() { # name, command...
    local name=$1 start=$SECONDS
    shift
    echo "[demo] $name: load average at start $(cut -d' ' -f1-3 /proc/loadavg)"
    if ! timeout "$LIMIT" "$@" >"$OUT/$name.log" 2>&1; then
        tail -n 20 "$OUT/$name.log"
        echo "[demo] $name failed"
        exit 1
    fi
    echo "[demo] $name: $((SECONDS - start)) s, load average at end $(cut -d' ' -f1-3 /proc/loadavg)"
}

run kiss_slam env kiss_slam_out_dir="$OUT/slam" kiss_slam_pipeline --dataloader nclt "$DATA/$SEQ"
run kiss_icp env kiss_icp_out_dir="$OUT/icp" kiss_icp_pipeline --dataloader nclt "$DATA/$SEQ"
python3 "$HERE/evaluate.py" "$OUT" "$SEQ" | tee "$OUT/result.txt"
