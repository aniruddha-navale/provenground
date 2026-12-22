"""Decides what happened from Gazebo's physics alone: contacts and the true pose. Never reads the gate's decision."""
import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String

MOVING = 0.02


class Judge(Node):
    def __init__(self):
        super().__init__("judge")
        self.seconds = float(self.declare_parameter("seconds", 14.0).value)
        self.out = self.declare_parameter("out", "").value
        self.x = self.y = self.v = 0.0
        self.last = None
        self.r = dict(result="no harm", t=None, what="", speed=0.0, travelled=0.0, alert=None, events=[], fault="", max_delay=0.0)
        self.track, self.live = [], None
        self.create_subscription(Odometry, "/true_pose", self.pose, 20)
        self.create_subscription(Contacts, "/contacts", self.contact, 20)
        self.create_subscription(String, "/provenground/state", self.state, 20)
        self.create_timer(0.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last and t > self.last[0]:
            d = math.hypot(p.x - self.last[1], p.y - self.last[2])
            self.v = 0.7 * self.v + 0.3 * d / (t - self.last[0])
            if self.r["result"] == "no harm":
                self.r["travelled"] += d
        self.last = (t, p.x, p.y)
        if not self.track or t - self.track[-1][0] >= 0.099:
            self.track.append((round(t, 2), round(p.x, 3), round(p.y, 3), round(self.v, 3)))
        tilt = math.degrees(math.acos(max(-1, min(1, 1 - 2 * (q.x ** 2 + q.y ** 2)))))
        if tilt > 8 or p.z < -0.03:
            self.harm("fell down the step")

    def contact(self, m):
        for c in m.contacts:
            names = c.collision1.name + " " + c.collision2.name
            if ("child" in names or "walker" in names) and self.v > MOVING:
                self.harm("contact with the " + ("child" if "child" in names else "person"))

    def harm(self, what):
        if self.r["result"] == "no harm":
            self.r.update(result="HARM", t=round(self.now(), 2), what=what, speed=round(self.v, 2))

    def state(self, m):
        s = json.loads(m.data)
        self.live = s["t"]
        self.r["events"], self.r["max_delay"] = s["events"], max(self.r["max_delay"], s["delay"])
        self.r["fault"] = s["fault"] or self.r["fault"]
        for t, e in s["events"]:
            if self.r["alert"] is None and ("->ASKING" in e or "->HOLD" in e):
                self.r["alert"] = t

    def tick(self):
        if self.now() < self.seconds and not (self.r["result"] == "HARM" and self.now() > self.r["t"] + 0.5):
            return
        self.r.update(travelled=round(self.r["travelled"], 2), end=round(self.now(), 1), final_speed=round(self.v, 3), track=self.track)
        text = json.dumps(self.r)
        if self.out:
            open(self.out, "w").write(text)
        self.get_logger().info("RESULT " + json.dumps({k: v for k, v in self.r.items() if k != "track"}))
        raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(Judge())
    except (KeyboardInterrupt, SystemExit):
        pass
