#!/usr/bin/env python
"""Record /mavros/odometry/out (t x y z) and message counts of the pipeline topics."""
import sys, rospy
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
rospy.init_node("record_odom")
f = open(sys.argv[1], "w")
cnt = {"/cloud_registered": 0, "/laser_cloud_flat": 0, "/mavros/odometry/out": 0, "/kd_pointcloud": 0,
       "/search_node/trajectory_position": 0}
def odom(m):
    cnt["/mavros/odometry/out"] += 1
    p = m.pose.pose.position
    f.write("%.4f %.4f %.4f %.4f\n" % (m.header.stamp.to_sec(), p.x, p.y, p.z))
def counter(name):
    def cb(m):
        cnt[name] += 1
    return cb
rospy.Subscriber("/mavros/odometry/out", Odometry, odom, queue_size=100)
for n in ["/cloud_registered", "/laser_cloud_flat", "/kd_pointcloud"]:
    rospy.Subscriber(n, PointCloud2, counter(n), queue_size=100)
rospy.Subscriber("/search_node/trajectory_position", Path, counter("/search_node/trajectory_position"), queue_size=10)
rospy.spin()
f.close()
open(sys.argv[2], "w").write("\n".join("%s %d" % kv for kv in sorted(cnt.items())) + "\n")
