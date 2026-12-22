"""The gate. In: depth clouds, odometry, the planner's wish, the person's buttons. Out: permits.

  /rim_*/points        sensor_msgs/PointCloud2   depth sensors, each in its own frame
  /odom                nav_msgs/Odometry         wheel odometry
  /cmd_vel_request     geometry_msgs/Twist       what the untrusted planner wants
  /person              sensor_msgs/Joy           buttons: 0 hold, 1 clear, 2 stop, 3 reset (a gamepad works)
  /provenground/permit std_msgs/String           signed permit for the motor node
  /provenground/dark   std_msgs/Float64          stamp of the scan for which the emitters must be off
  /provenground/state  std_msgs/String           JSON for people and logs
"""
import json
import math
import os
import signal

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from provenground.handoff import PersonInput
from provenground.pipeline import ProvenGround
from rclpy.node import Node
from sensor_msgs.msg import Joy, PointCloud2
from std_msgs.msg import Float64, String

from .cloud import CloudToScan, read_xyz
from .robot import DEV, KEY, MOUNTS, SCAN_DT, TOPICS


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class GateNode(Node):
    MAX_DELAY = DEV.latency - 0.05       # s from scan to decision; the rest is for the motor side
    ORDER_TIME = 0.08                    # s the sensor needs to act on the emitter order

    def __init__(self):
        super().__init__("provenground_gate")
        self.freeze_at = float(self.declare_parameter("freeze_at", 0.0).value)     # test only: hang this process
        self.pg = ProvenGround(DEV, KEY)
        self.conv = CloudToScan(DEV, MOUNTS)
        self.parts, self.dark = {}, []
        self.want, self.want_t = (0.0, 0.0), -1.0
        self.v, self.pose = 0.0, None
        self.person = PersonInput()
        for k, t in enumerate(TOPICS):
            self.create_subscription(PointCloud2, t + "/points", lambda m, k=k: self.cloud(k, m), 5)
        self.create_subscription(Odometry, "/odom", self.odom, 10)
        self.create_subscription(Twist, "/cmd_vel_request", self.request, 10)
        self.create_subscription(Joy, "/person", self.buttons, 10)
        self.permit = self.create_publisher(String, "/provenground/permit", 10)
        self.dark_pub = self.create_publisher(Float64, "/provenground/dark", 10)
        self.state = self.create_publisher(String, "/provenground/state", 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom(self, m):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        self.v = m.twist.twist.linear.x
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def request(self, m):
        self.want, self.want_t = (m.linear.x, m.angular.z), self.now()

    def buttons(self, m):
        b = [bool(x) for x in list(m.buttons)[:4]] + [False] * 4
        self.person = PersonInput(b[0], b[1], b[2], b[3])

    def cloud(self, k, m):
        t = sec(m.header.stamp)
        part = self.parts.setdefault(round(t * 1000), {})
        part[k] = m
        if len(part) < len(TOPICS):
            return
        self.parts = {q: v for q, v in self.parts.items() if q > round(t * 1000)}
        self.tick(t, [read_xyz(part[i]) for i in range(len(TOPICS))])

    def tick(self, stamp, clouds):
        now = self.now()
        if self.freeze_at and now >= self.freeze_at:
            self.get_logger().warning("freezing this process, as the test asks")
            os.kill(os.getpid(), signal.SIGSTOP)
        blinked = any(abs(stamp - d) < SCAN_DT / 2 for d in self.dark)
        self.dark = [d for d in self.dark if d > stamp - 1.0]       # kept: two scans can fall into one slot
        v, w = self.want if now - self.want_t < 0.3 else (0.0, 0.0)
        late = now - stamp > self.MAX_DELAY
        if late:                                     # slower than the stopping distance allows for
            v = 0.0
        permit = self.pg.step(now, self.conv.scan(clouds), v, w, self.v, self.person, blinked, self.pose)
        self.permit.publish(String(data=json.dumps([*permit[:4], permit[4].hex()])))
        if self.pg.blink_next:                       # far enough ahead that the order arrives before the scan is taken
            self.dark.append(stamp + SCAN_DT * math.ceil((now + self.ORDER_TIME - stamp) / SCAN_DT))
            self.dark_pub.publish(Float64(data=self.dark[-1]))
        d = self.pg.last
        self.state.publish(String(data=json.dumps(dict(
            t=round(now, 3), delay=round(now - stamp, 3), state=self.pg.handoff.state, v=round(permit[2], 3),
            why="decision too late" if late else d.reason, proven=round(min(d.proven, 9.0), 3), fault=d.sensor_fault, events=self.pg.handoff.events))))


def main():
    rclpy.init()
    try:
        rclpy.spin(GateNode())
    except KeyboardInterrupt:
        pass
