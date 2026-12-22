#!/usr/bin/env python3
"""Resource benchmark: system (tegrastats) + per-process (psutil) sampling at 1 Hz.

Usage: benchmark.py <seconds> <out_dir> [--label NAME] [--proc PATTERN ...]
Writes <out_dir>/<label>_system.csv, <label>_procs.csv, <label>_summary.json (mean/max/p95/p99).
Default process patterns: glim_rosnode, livox_ros_driver2_node, odom_bridge, robot_state_publisher.
Add the RL/RT controller binary with --proc <name>. Average CPU says nothing about RT deadlines:
measure jitter / deadline misses with the controller's own instrumentation (docs/BENCHMARK.md).
"""
import argparse
import csv
import json
import pathlib
import re
import subprocess
import time

import numpy as np
import psutil

TEGRA = {
    "ram_mb": re.compile(r"RAM (\d+)/"),
    "gpu_pct": re.compile(r"GR3D_FREQ (\d+)%"),
    "cpu_temp_c": re.compile(r"cpu@([\d.]+)C"),
    "tj_temp_c": re.compile(r"tj@([\d.]+)C"),
    "vdd_in_mw": re.compile(r"VDD_IN (\d+)mW"),
    "vdd_cpu_gpu_cv_mw": re.compile(r"VDD_CPU_GPU_CV (\d+)mW"),
}


def parse_tegra(line):
    row = {k: float(m.group(1)) for k, r in TEGRA.items() if (m := r.search(line))}
    cpus = re.search(r"CPU \[([^\]]*)\]", line)
    if cpus:
        for i, c in enumerate(cpus.group(1).split(",")):
            m = re.match(r"(\d+)%", c)
            row[f"cpu{i}_pct"] = float(m.group(1)) if m else float("nan")  # "off" cores
    return row


def stats(values):
    v = np.asarray([x for x in values if np.isfinite(x)], dtype=float)
    if not v.size:
        return None
    return {"mean": round(float(v.mean()), 2), "max": round(float(v.max()), 2),
            "p95": round(float(np.percentile(v, 95)), 2), "p99": round(float(np.percentile(v, 99)), 2), "n": int(v.size)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("seconds", type=int)
    ap.add_argument("out_dir")
    ap.add_argument("--label", default=time.strftime("bench_%Y%m%d_%H%M%S"))
    ap.add_argument("--proc", nargs="*", default=["glim_rosnode", "livox_ros_driver2_node", "odom_bridge", "robot_state_publisher"])
    a = ap.parse_args()
    out = pathlib.Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)

    tegra = subprocess.Popen(["tegrastats", "--interval", "1000"], stdout=subprocess.PIPE, text=True)
    procs = {}
    sys_rows, proc_rows = [], []
    t0 = time.time()
    try:
        while time.time() - t0 < a.seconds:
            line = tegra.stdout.readline()
            t = round(time.time() - t0, 1)
            sys_rows.append({"t": t, **parse_tegra(line)})
            for p in psutil.process_iter(["pid", "cmdline"]):
                exe = pathlib.Path((p.info["cmdline"] or [""])[0]).name  # executable only, not its arguments
                name = next((n for n in a.proc if n == exe), None)
                if name and p.pid not in procs:
                    procs[p.pid] = (name, p)
                    p.cpu_percent()  # prime
            for pid, (name, p) in list(procs.items()):
                try:
                    with p.oneshot():
                        proc_rows.append({"t": t, "name": name, "pid": pid, "cpu_pct": p.cpu_percent(),
                                          "rss_mb": round(p.memory_info().rss / 2**20, 1), "threads": p.num_threads(),
                                          "affinity": ",".join(map(str, p.cpu_affinity()))})
                except psutil.NoSuchProcess:
                    del procs[pid]
    finally:
        tegra.terminate()

    for rows, suffix in ((sys_rows, "system"), (proc_rows, "procs")):
        if rows:
            keys = sorted({k for r in rows for k in r}, key=lambda k: (k != "t", k))
            with open(out / f"{a.label}_{suffix}.csv", "w", newline="") as f:
                w = csv.DictWriter(f, keys)
                w.writeheader()
                w.writerows(rows)
    summary = {"label": a.label, "duration_s": a.seconds,
               "system": {k: stats([r.get(k, float("nan")) for r in sys_rows]) for k in sorted({k for r in sys_rows for k in r} - {"t"})},
               "processes": {}}
    for name in sorted({r["name"] for r in proc_rows}):
        rs = [r for r in proc_rows if r["name"] == name]
        summary["processes"][name] = {"cpu_pct": stats([r["cpu_pct"] for r in rs]), "rss_mb": stats([r["rss_mb"] for r in rs]),
                                      "threads_max": max(r["threads"] for r in rs), "affinity": sorted({r["affinity"] for r in rs})}
    (out / f"{a.label}_summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary["processes"], indent=2))
    for k in ("vdd_in_mw", "gpu_pct", "ram_mb", "cpu_temp_c"):
        print(k, summary["system"].get(k))


if __name__ == "__main__":
    main()
