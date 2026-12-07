#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Write a synthetic Livox Avia rosbag (replication helper, not upstream).

/livox/lidar  livox_ros_driver/CustomMsg at 50 Hz (6 lines, 800 pts/line/frame =
              240 kpts/s, continuous rosette-like line patterns over a 70.4 x 77.2 deg
              FOV, per-point offset_time, tag 0x10, 2 cm range noise), and
/livox/imu    sensor_msgs/Imu at 200 Hz (acceleration in g, like the Avia IMU),
for a sensor that is static for 3 s and then moves smoothly (no rotation) inside a
20 x 12 x 4 m room with pillars and a 20 mm bar. Ground truth goes to <out>.gt.txt
(t x y z). Usage: gen_livox_bag.py <out.bag> [duration_s]
"""
import math
import sys

import numpy as np
import rosbag
import rospy
from livox_ros_driver.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import Imu

G = 9.8099
ROOM = (np.array([-5.0, -6.0, -1.0]), np.array([15.0, 6.0, 3.0]))   # sensor starts at origin, 1 m above floor
PILLARS = [(3.0, 2.5, 0.3), (6.0, -2.0, 0.3), (9.0, 1.5, 0.4), (4.5, -0.4, 0.010),
           (2.5, -2.5, 0.25), (5.0, 3.5, 0.3), (7.0, -3.5, 0.5), (11.0, -1.0, 0.5),
           (12.0, 3.0, 0.4), (10.0, 4.5, 0.3), (13.0, -4.0, 0.6)]  # (cx, cy, r): pillars + a 20 mm bar
T_STATIC = 3.0


def traj(t):
    """position, acceleration (world = sensor orientation, no rotation)."""
    if t < T_STATIC:
        return np.zeros(3), np.zeros(3)
    s = t - T_STATIC
    w = 0.4
    # x: smooth start (1-cos) then forward; y,z gentle oscillation
    p = np.array([2.5 * (w * s - math.sin(w * s)) / 1.0 * 0.5, 0.5 * (1 - math.cos(0.6 * s)), 0.2 * (1 - math.cos(0.8 * s))])
    a = np.array([2.5 * 0.5 * w * w * math.sin(w * s), 0.5 * 0.36 * math.cos(0.6 * s), 0.2 * 0.64 * math.cos(0.8 * s)])
    return p, a


def raycast(o, d):
    n = len(d)
    lo, hi = ROOM
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (lo - o) / d
        t2 = (hi - o) / d
        tfar = np.where(d > 0, t2, t1)
        tmin = np.nanmin(np.where(np.isfinite(tfar), tfar, np.inf), axis=1)
        for cx, cy, r in PILLARS:
            a = d[:, 0] ** 2 + d[:, 1] ** 2
            b = 2 * ((o[0] - cx) * d[:, 0] + (o[1] - cy) * d[:, 1])
            c = (o[0] - cx) ** 2 + (o[1] - cy) ** 2 - r * r
            disc = b * b - 4 * a * c
            tc = (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a)
            ok = (disc >= 0) & (tc > 0)
            tmin = np.where(ok, np.minimum(tmin, tc), tmin)
    return tmin


def main():
    out = sys.argv[1]
    dur = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
    rng = np.random.RandomState(0)
    bag = rosbag.Bag(out, "w")
    gt = open(out + ".gt.txt", "w")
    t0 = 1600000000.0
    # IMU 200 Hz
    for k in range(int(dur * 200)):
        t = k / 200.0
        _, a = traj(t)
        m = Imu()
        m.header.stamp = rospy.Time.from_sec(t0 + t)
        m.header.frame_id = "livox_frame"
        m.orientation.w = 1.0
        acc = (a + np.array([0, 0, G])) / G + rng.normal(0, 0.002, 3)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc
        gyr = rng.normal(0, 0.001, 3)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyr
        bag.write("/livox/imu", m, m.header.stamp)
    # LiDAR 50 Hz, 6 lines x 800 points
    npl, nl, fdt = 800, 6, 0.02
    fh, fv = math.radians(35.2), math.radians(38.6)
    for f in range(int(dur * 50)):
        tf = f * fdt
        ts = tf + (np.arange(npl) / float(npl)) * fdt          # point times within frame
        pts = []
        for line in range(nl):
            # continuous Lissajous-like pattern per line (neighbouring points are close)
            ph = 2 * math.pi * line / nl
            u = 2 * math.pi * (ts / 0.1)                        # one petal sweep per 0.1 s
            az = fh * np.sin(u * 1.0 + ph) * np.cos(0.37 * u + 0.5 * ph + 0.9 * f)
            el = fv * np.sin(u * 1.0 + ph + math.pi / 2) * np.cos(0.37 * u + 0.5 * ph + 0.9 * f)
            d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
            P = np.array([traj(t)[0] for t in ts])
            # ray from the sensor pose at each point's time
            rr = np.empty(npl)
            for i in range(0, npl, 100):
                rr[i:i + 100] = raycast(P[i], d[i:i + 100])
            rr += rng.normal(0, 0.02, npl)
            body = d * rr[:, None]                                # sensor frame (no rotation)
            pts.append((line, body))
        m = CustomMsg()
        m.header.stamp = rospy.Time.from_sec(t0 + tf)
        m.header.frame_id = "livox_frame"
        m.timebase = int(round((t0 + tf) * 1e9))
        m.lidar_id = 0
        plist = []
        for i in range(npl):           # interleave the 6 lines as the driver does
            for line, body in pts:
                cp = CustomPoint()
                cp.offset_time = int(round(i / float(npl) * fdt * 1e9))
                cp.x, cp.y, cp.z = float(body[i, 0]), float(body[i, 1]), float(body[i, 2])
                cp.reflectivity, cp.tag, cp.line = 100, 0x10, line
                plist.append(cp)
        m.points = plist
        m.point_num = len(plist)
        bag.write("/livox/lidar", m, m.header.stamp)
        p, _ = traj(tf)
        gt.write("%.4f %.4f %.4f %.4f\n" % (t0 + tf, p[0], p[1], p[2]))
    bag.close()
    gt.close()
    print("[gen] wrote %s (%.0f s, %d lidar frames)" % (out, dur, int(dur * 50)))


if __name__ == "__main__":
    main()
