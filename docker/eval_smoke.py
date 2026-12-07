#!/usr/bin/env python
"""Evaluate run_fastlio_smoke.sh: odometry error vs ground truth + per-module timings."""
import glob, re, sys
import numpy as np
out, gtf = sys.argv[1], sys.argv[2]
cnt = dict(l.split() for l in open(out + "/topics.txt")) if glob.glob(out + "/topics.txt") else {}
for k, v in sorted(cnt.items()):
    print("[smoke] topic %-34s %s msgs" % (k, v))
gt = np.loadtxt(gtf)
try:
    od = np.loadtxt(out + "/odom.txt", ndmin=2)
except Exception:
    od = np.zeros((0, 4))
ok = len(od) > 50
if ok:
    gx = np.stack([np.interp(od[:, 0], gt[:, 0], gt[:, i]) for i in (1, 2, 3)], 1)
    err = np.linalg.norm(od[:, 1:] - gx, axis=1)
    travelled = np.sum(np.linalg.norm(np.diff(gt[:, 1:], axis=0), axis=1))
    print("[smoke] FAST_LIO odometry: %d poses, GT path %.2f m, position RMSE %.3f m, max %.3f m, final error %.3f m" % (
        len(od), travelled, np.sqrt(np.mean(err ** 2)), err.max(), err[-1]))
    # synthetic, approximate Avia scan pattern: FAST_LIO tracks it, but run-to-run RMSE varies
    # (0.15-0.35 m observed, incl. the odometry stamp lag; occasional y drift in the static phase)
    ok = np.sqrt(np.mean(err ** 2)) < 0.5
else:
    print("[smoke] FAST_LIO odometry: only %d poses" % len(od))
logs = "".join(open(f).read() for f in glob.glob(out + "/roslog/*/*.log") + glob.glob(out + "/fastlio.log"))
tot = [float(x) for x in re.findall(r"map incre [0-9.eE+-]+ total ([0-9.eE+-]+)", logs)]
if tot:
    print("[smoke] FAST_LIO laserMapping running-average time per scan: %.2f ms (last of %d scans)" % (tot[-1] * 1000, len(tot)))
pl = open(out + "/planner.log").read()
ts = [float(x) * 1000 for x in re.findall(r"KINODYNAMIC SEARCH TIME: ([0-9.eE+-]+)", pl)]
print("[smoke] planner: %d searches%s" % (len(ts), (", mean %.2f ms, max %.2f ms" % (np.mean(ts), max(ts))) if ts else ""))
print("[smoke]   (planner times here are measured on the bag's simulated /clock, ~10 ms granularity: use run_demo.sh for planner timings)")
ok = ok and int(cnt.get("/cloud_registered", 0)) > 100 and int(cnt.get("/kd_pointcloud", 0)) > 100
print("[smoke] RESULT: %s" % ("PASS" if ok else "FAIL"))
