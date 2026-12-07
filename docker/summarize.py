#!/usr/bin/env python
"""Summarize run_demo.sh output: per-episode sim results + planner search times."""
import json, re, sys
out, scen = sys.argv[1], sys.argv[2:]
rows, allok = [], True
STRESS = ("thrown_ball", "bars_ball")   # reported, not part of PASS
print("\n[demo] %-12s %-7s %-5s %-9s %-6s %-11s %-12s %-14s %-10s" % (
    "scenario", "success", "goal", "clear[m]", "plans", "search[ms]", "search max", "kd upd[ms]/Hz", "fails"))
for s in scen:
    res = None
    for line in open("%s/sim_%s.log" % (out, s)):
        if line.startswith("[sim] EPISODE "):
            res = json.loads(line[len("[sim] EPISODE "):])
    log = open("%s/planner_%s.log" % (out, s)).read()
    ts = [float(x) * 1000 for x in re.findall(r"KINODYNAMIC SEARCH TIME: ([0-9.eE+-]+)", log)]
    fails = log.count("Can't find path")
    if res is None:
        print("[demo] %-12s NO RESULT" % s); allok = False; continue
    if s not in STRESS:
        allok &= res["success"]
    print("[demo] %-12s %-7s %-5s %-9.3f %-6d %-11s %-12s %-14s %-10d" % (
        s, res["success"], res["reached"], res["min_clearance_m"], res["trajectories"],
        "%.2f" % (sum(ts) / len(ts)) if ts else "-", "%.2f" % max(ts) if ts else "-",
        "%.2f/%.0f" % (res["kd_latency_ms_mean"], res["kd_update_hz"]), fails))
    print("[demo]   final distance to goal %.2f m, flight time %s s" % (res["final_goal_dist_m"], res["flight_time_s"]))
    if res.get("ball_thrown"):
        print("[demo]   ball: min clearance %.3f m" % res["min_clearance_ball_m"])
print("[demo] search[ms] = KINODYNAMIC SEARCH TIME printed by path_planning_node (search + trajectory sampling);")
print("[demo] kd upd = /cloud_registered stamp -> /kd_pointcloud stamp (cutoff + voxel filter + KD-tree build), and rate")
print("[demo] PASS = every non-stress scenario reaches the goal with >= 0.20 m clearance; %s are stress tests (reported only)" % (STRESS,))
print("[demo] RESULT: %s" % ("PASS" if allok else "FAIL"))
