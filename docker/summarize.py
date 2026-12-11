#!/usr/bin/env python3
"""Summarise rmpcpp_planner_runtest stats.txt files and print a PASS/FAIL line."""
import glob, os, sys
NRUNS = int(os.environ.get("N_RUNS", "10"))

out = sys.argv[1]
names = {"1": "raycast-GPU", "0": "ESDF"}
rows = []
for f in sorted(glob.glob(os.path.join(out, "policy*", "obstacles*", "stats.txt"))):
    pol = f.split("policy")[1].split("/")[0]
    with open(f) as fh:
        hdr = fh.readline().split()
        val = fh.readline().split()
    d = dict(zip(hdr, val))
    rows.append((pol, int(d["obstacles"]), float(d["success_rate"]), int(float(d["success"])),
                 float(d["success_time_mean"]) * 1e3, float(d["integration_steps_mean"]),
                 float(d["integrations_per_sec_mean"]), float(d["length_mean"]),
                 float(d["world_density_mean"])))
rows.sort(key=lambda r: (r[0] != "1", r[1]))
print("\n[demo] policy       obstacles  success  time_ms  steps   steps/s    length_m  density")
for r in rows:
    print("[demo] %-12s %9d  %4d/%-3d %8.1f %6.0f %9.0f %9.2f %8.3f" %
          (names.get(r[0], r[0]), r[1], r[3], NRUNS, r[4], r[5], r[6], r[7], r[8]))
ray = [r for r in rows if r[0] == "1"]
if not ray:
    print("[demo] RESULT: FAIL (no raycasting results)"); sys.exit(1)
succ = sum(r[3] for r in ray); total = NRUNS * len(ray)
rate_min = min(r[6] for r in ray if r[3] > 0) if succ else 0
ok = succ > 0 and rate_min >= 1000 and ray[0][2] >= 0.8
print("[demo] raycasting RMP: %d successful runs, lowest mean integration rate %.0f steps/s (kHz target: >=1000)" % (succ, rate_min))
print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
sys.exit(0 if ok else 1)
