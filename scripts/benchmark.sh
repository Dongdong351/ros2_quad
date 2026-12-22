#!/usr/bin/env bash
# Usage: benchmark.sh <seconds> <label> [--proc <controller_binary> ...]
# Runs on CPU 0 (housekeeping core), never on the RT cores. Results: docs/benchmarks/<label>_*.
set -eo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
secs="${1:?seconds}"; label="${2:?label}"; shift 2
exec taskset -c 0 python3 -I "$WS/scripts/benchmark.py" "$secs" "$WS/docs/slam/benchmarks" --label "$label" "$@"
