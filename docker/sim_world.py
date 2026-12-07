#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Synthetic closed-loop world for path_planning_node (replication helper, not upstream).

Replaces FAST_LIO + PX4 for one episode:
  * publishes /cloud_registered (sensor_msgs/PointCloud2, frame camera_init) at 50 Hz:
    a ray-cast Livox-Avia-like scan (70.4 x 77.2 deg FOV, 4800 random rays/frame =
    240 kpts/s, 2 cm range noise) of the ground plane, thin vertical bars and an
    optional thrown ball, expressed in the world frame like FAST_LIO's registered scan;
  * publishes /mavros/odometry/out at 100 Hz for a UAV that tracks the last planned
    trajectory (/search_node/trajectory_position, 0.01 s per pose) perfectly, and
    /demo_node/trajectory_time_index (the index the planner uses as replan start);
  * publishes the goal once on /goal;
  * measures: goal reached, min clearance to the true obstacle surfaces, number of
    planned trajectories, cloud -> KD-tree update latency (/kd_pointcloud stamps).
Prints one line "[sim] EPISODE {json}" and exits.
"""
import json
import math
import sys

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Int64

G = 9.81


def scenario(name):
    bars = []    # (cx, cy, radius, height[, appears when UAV x >= this])
    ball = None  # dict
    if name in ("bars20mm", "bars_ball"):
        bars = [(3.0, 0.0, 0.010, 3.0), (5.5, 0.3, 0.010, 3.0)]
    if name == "bars_forest":
        rng = np.random.RandomState(7)
        while len(bars) < 8:
            cx, cy = rng.uniform(2.0, 7.0), rng.uniform(-1.5, 1.5)
            if all(math.hypot(cx - b[0], cy - b[1]) > 1.2 for b in bars):
                bars.append((cx, cy, rng.choice([0.010, 0.020]), 3.0))
    if name == "raised_bar":
        # paper Sec. V-A: a 20 mm bar suddenly raised into the corridor in front of the UAV;
        # here it appears 2.5 m ahead (at x = 4.5 m) when the UAV passes x = 2.0 m
        bars = [(4.5, 0.0, 0.010, 3.0, 2.0)]
    if name in ("thrown_ball", "bars_ball"):
        # ball (r = 0.1 m) thrown across the straight-line course from y = -3 m at 5 m/s,
        # timed to reach y = 0, z = 1 m when the UAV would reach x = xc
        ball = dict(r=0.10, xc=4.0 if name == "thrown_ball" else 4.3, y0=-3.0, vy=5.0, zc=1.0)
    return bars, ball


class Sim(object):
    def __init__(self):
        self.name = rospy.get_param("~scenario", "bars20mm")
        self.goal = np.array([rospy.get_param("~goal_x", 9.0), 0.0, 1.0])
        self.timeout = rospy.get_param("~timeout", 25.0)
        self.clear_thr = rospy.get_param("~clearance", 0.20)
        self.all_bars, self.ball = scenario(self.name)
        self.bars = []
        self.rng = np.random.RandomState(1)
        self.pos = np.array([0.0, 0.0, 1.0])
        self.vel = np.zeros(3)
        self.path = None
        self.path_t0 = None
        self.path_i0 = 0
        self.path_done = False
        self.max_x = 0.0
        self.t_done = None
        self.n_paths = 0
        self.ball_t0 = None
        self.min_clear = float("inf")
        self.min_clear_ball = float("inf")
        self.sent = []
        self.kd_lat = []
        self.kd_n = 0
        self.pub_cloud = rospy.Publisher("/cloud_registered", PointCloud2, queue_size=1)
        self.pub_odom = rospy.Publisher("/mavros/odometry/out", Odometry, queue_size=1)
        self.pub_goal = rospy.Publisher("/goal", PoseStamped, queue_size=1, latch=True)
        self.pub_idx = rospy.Publisher("/demo_node/trajectory_time_index", Int64, queue_size=10)
        rospy.Subscriber("/search_node/trajectory_position", Path, self.on_path, queue_size=10)
        rospy.Subscriber("/kd_pointcloud", PointCloud2, self.on_kd, queue_size=100)

    # ------------------------------------------------------------------ callbacks
    def on_path(self, msg):
        pts = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses])
        if len(pts) < 2:
            return
        n = min(len(pts), 60)
        i0 = int(np.argmin(np.linalg.norm(pts[:n] - self.pos, axis=1)))
        self.path, self.path_i0, self.path_t0 = pts, i0, rospy.get_time()
        self.n_paths += 1

    def on_kd(self, msg):
        t = msg.header.stamp.to_sec()
        prev = [s for s in self.sent[-200:] if s <= t]
        if prev:
            self.kd_lat.append(t - prev[-1])
        self.kd_n += 1

    # ------------------------------------------------------------------ world
    def ball_pos(self, t):
        b = self.ball
        if b is None or self.ball_t0 is None:
            return None
        dt = t - self.ball_t0
        y = b["y0"] + b["vy"] * dt
        if y > 4.0:
            return None
        tc = -b["y0"] / b["vy"]          # time of crossing y = 0
        vz0 = G * tc / 2.0               # parabola symmetric around crossing ...
        z0 = b["zc"] - (vz0 * tc - 0.5 * G * tc * tc)
        return np.array([b["xc"], y, z0 + vz0 * dt - 0.5 * G * dt * dt])

    def scan(self, t):
        n = 4800
        az = np.radians(self.rng.uniform(-35.2, 35.2, n))
        el = np.radians(self.rng.uniform(-38.6, 38.6, n))
        d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
        o = self.pos
        tmin = np.full(n, 40.0)
        with np.errstate(divide="ignore", invalid="ignore"):
            tg = np.where(d[:, 2] < -1e-6, -o[2] / d[:, 2], np.inf)  # ground z = 0
            tmin = np.minimum(tmin, tg)
            for cx, cy, r, h in self.bars:
                a = d[:, 0] ** 2 + d[:, 1] ** 2
                b = 2 * ((o[0] - cx) * d[:, 0] + (o[1] - cy) * d[:, 1])
                c = (o[0] - cx) ** 2 + (o[1] - cy) ** 2 - r * r
                disc = b * b - 4 * a * c
                tc = (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a)
                z = o[2] + tc * d[:, 2]
                ok = (disc >= 0) & (tc > 0) & (z >= 0) & (z <= h)
                tmin = np.where(ok, np.minimum(tmin, tc), tmin)
            bp = self.ball_pos(t)
            if bp is not None:
                oc = o - bp
                b = 2 * d.dot(oc)
                c = oc.dot(oc) - self.ball["r"] ** 2
                disc = b * b - 4 * c
                ts = (-b - np.sqrt(np.maximum(disc, 0))) / 2
                ok = (disc >= 0) & (ts > 0)
                tmin = np.where(ok, np.minimum(tmin, ts), tmin)
        hit = tmin < 40.0
        rr = tmin[hit] + self.rng.normal(0, 0.02, hit.sum())
        return (o + d[hit] * rr[:, None]).astype(np.float32)

    def clearance(self, t):
        c = float("inf")
        for cx, cy, r, h in self.bars:
            c = min(c, math.hypot(self.pos[0] - cx, self.pos[1] - cy) - r)
        bp = self.ball_pos(t)
        if bp is not None:
            cb = np.linalg.norm(self.pos - bp) - self.ball["r"]
            self.min_clear_ball = min(self.min_clear_ball, cb)
            c = min(c, cb)
        c = min(c, self.pos[2])  # ground
        return c

    # ------------------------------------------------------------------ publishing
    def publish_cloud(self, pts, stamp):
        m = PointCloud2()
        m.header.stamp = stamp
        m.header.frame_id = "camera_init"
        m.height, m.width = 1, len(pts)
        m.fields = [PointField(nm, 4 * i, PointField.FLOAT32, 1) for i, nm in enumerate("xyz")]
        m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 12, 12 * len(pts), True
        m.data = pts.tobytes()
        self.sent.append(stamp.to_sec())
        self.pub_cloud.publish(m)

    def publish_odom(self, stamp):
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = "camera_init"
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = self.pos
        m.pose.pose.orientation.w = 1.0
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = self.vel
        self.pub_odom.publish(m)

    def step_uav(self, now):
        if self.path is None:
            return
        idx = self.path_i0 + int((now - self.path_t0) / 0.01)
        last = len(self.path) - 1
        i = min(idx, last)
        newpos = self.path[i]
        j = min(i + 1, last)
        self.vel = (self.path[j] - self.path[i]) / 0.01 if j > i else np.zeros(3)
        self.pos = newpos.copy()
        self.pub_idx.publish(Int64(data=i))
        self.path_done = idx >= last

    # ------------------------------------------------------------------ main loop
    def run(self):
        rate = rospy.Rate(100)
        t_start = rospy.get_time()
        goal_sent = False
        k = 0
        reached = False
        t_goal = None
        while not rospy.is_shutdown():
            now = rospy.get_time()
            stamp = rospy.Time.now()
            el = now - t_start
            self.step_uav(now)
            self.max_x = max(self.max_x, self.pos[0])
            self.publish_odom(stamp)
            if k % 2 == 0:
                self.publish_cloud(self.scan(now), stamp)
            if not goal_sent and el > 2.0:
                g = PoseStamped()
                g.header.stamp, g.header.frame_id = stamp, "camera_init"
                g.pose.position.x, g.pose.position.y, g.pose.position.z = self.goal
                g.pose.orientation.w = 1.0
                self.pub_goal.publish(g)
                goal_sent = True
                t_goal = now
            if self.ball is not None and self.ball_t0 is None and self.pos[0] > 0.5:
                # trigger: ball reaches y = 0 when the UAV, at its current x speed, reaches xc
                t_cross = -self.ball["y0"] / self.ball["vy"]
                vx = max(self.vel[0], 0.5)
                if self.ball["xc"] - self.pos[0] <= vx * t_cross:
                    self.ball_t0 = now
            self.bars = [b[:4] for b in self.all_bars
                         if len(b) < 5 or b[4] <= self.max_x]
            if goal_sent:
                self.min_clear = min(self.min_clear, self.clearance(now))
            # goal reached: within 0.35 m, or the last trajectory has been flown completely
            # (no new one for 1 s) and ended inside the planner's own terminal tolerance
            # (KinodynamicAstar "near end": ceil(1/resolution_astar) = 10 cells = 1.0 m)
            dist = np.linalg.norm(self.pos - self.goal)
            if dist < 0.35:
                reached = True
                break
            if goal_sent and self.path_done:
                self.t_done = self.t_done or now
                if now - self.t_done > 1.0:
                    reached = bool(dist <= 1.0)
                    break
            else:
                self.t_done = None
            if goal_sent and now - t_goal > self.timeout:
                break
            k += 1
            rate.sleep()
        lat = np.array(self.kd_lat) * 1000 if self.kd_lat else np.array([float("nan")])
        dur = rospy.get_time() - t_start
        res = dict(
            scenario=self.name, reached=reached,
            flight_time_s=round(rospy.get_time() - t_goal, 2) if t_goal else None,
            min_clearance_m=round(self.min_clear, 3),
            min_clearance_ball_m=(round(self.min_clear_ball, 3) if self.ball is not None and self.ball_t0 else None),
            ball_thrown=self.ball is not None and self.ball_t0 is not None,
            collision=bool(self.min_clear < self.clear_thr),
            trajectories=self.n_paths,
            clouds_sent=len(self.sent), kd_updates=self.kd_n,
            kd_update_hz=round(self.kd_n / dur, 1),
            kd_latency_ms_mean=round(float(np.mean(lat)), 2),
            kd_latency_ms_p95=round(float(np.percentile(lat, 95)), 2),
            final_goal_dist_m=round(float(np.linalg.norm(self.pos - self.goal)), 2),
            final_pos=[round(float(v), 2) for v in self.pos],
        )
        res["success"] = bool(reached and not res["collision"])
        print("[sim] EPISODE " + json.dumps(res))
        sys.stdout.flush()


if __name__ == "__main__":
    rospy.init_node("sim_world")
    Sim().run()
