"""Stands in for the depth sensor driver: obeys the emitter switch, and fails on request.

Gazebo's sensor has no emitter to switch off and never breaks, so both are added here. On a real robot this
is the sensor's own driver, and only the emitter switch is needed.
"""
import json

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64

from .cloud import CloudToScan, read_xyz, write_xyz
from .gate_node import sec
from .robot import DEV, MOUNTS, SCAN_DT, TOPICS


class RimDriver(Node):
    def __init__(self):
        super().__init__("rim_driver")
        self.fault = json.loads(self.declare_parameter("fault", "{}").value)      # {"kind": ..., "t": seconds}
        self.puddle = json.loads(self.declare_parameter("puddle", "[]").value)    # [x0, x1, y0, y1], returns nothing
        self.conv, self.dark = CloudToScan(DEV, MOUNTS), []
        self.pose, self.frozen, self.rng = (0.0, 0.0, 0.0), {}, np.random.default_rng(1)
        self.pubs = [self.create_publisher(PointCloud2, t + "/points", 5) for t in TOPICS]
        for k, t in enumerate(TOPICS):
            self.create_subscription(PointCloud2, t + "/gz/points", lambda m, k=k: self.cloud(k, m), 5)
        self.create_subscription(Float64, "/provenground/dark", lambda m: self.dark.append(m.data), 10)
        self.create_subscription(Odometry, "/true_pose", self.odom, 10)

    def odom(self, m):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        self.pose = (p.x, p.y, 2 * np.arctan2(q.z, q.w))

    def cloud(self, k, m):
        t, p = sec(m.header.stamp), read_xyz(m)
        p = p[np.isfinite(p).all(axis=1)]
        if self.puddle:
            b = self.conv.to_base(k, p)
            x, y, th = self.pose
            gx, gy = x + b[:, 0] * np.cos(th) - b[:, 1] * np.sin(th), y + b[:, 0] * np.sin(th) + b[:, 1] * np.cos(th)
            x0, x1, y0, y1 = self.puddle
            p = p[~((gx > x0) & (gx < x1) & (gy > y0) & (gy < y1) & (b[:, 2] < 0.02))]
        dark = any(abs(t - d) < SCAN_DT / 2 for d in self.dark)
        self.dark = [d for d in self.dark if d > t - 1.0]
        kind = self.fault.get("kind", "") if t >= self.fault.get("t", 1e9) else ""
        if kind == "fakes_ground":                 # ignores the switch and keeps repeating its last good view
            old = self.frozen.setdefault(k, p)
            p = old + self.rng.normal(0, 0.003, old.shape)
        elif dark or kind == "stuck_at_clear":
            p = p[:0]
        self.pubs[k].publish(write_xyz(m, p))


def main():
    rclpy.init()
    try:
        rclpy.spin(RimDriver())
    except KeyboardInterrupt:
        pass
