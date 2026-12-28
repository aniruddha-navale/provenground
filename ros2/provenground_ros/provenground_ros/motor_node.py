"""Runs next to the motor controller, as its own process. Without a fresh permit it sends zero.

If the gate goes quiet it also says so on /provenground/alarm (std_msgs/Bool). Wire that to a buzzer or a phone."""
import json

import rclpy
from geometry_msgs.msg import Twist
from provenground.motor import MotorGuard
from rclpy.node import Node
from std_msgs.msg import Bool, String

from .robot import DEV, KEY


class MotorNode(Node):
    def __init__(self):
        super().__init__("provenground_motor")
        self.bypass = self.declare_parameter("bypass", False).value      # comparison runs only
        self.guard, self.want = MotorGuard(KEY, DEV.cruise), Twist()
        self.create_subscription(String, "/provenground/permit", self.permit, 10)
        self.create_subscription(Twist, "/cmd_vel_request", lambda m: setattr(self, "want", m), 10)
        self.out = self.create_publisher(Twist, "/cmd_vel", 10)
        self.alarm, self.alarmed = self.create_publisher(Bool, "/provenground/alarm", 10), False
        self.create_timer(0.02, self.tick)
        if self.bypass:
            self.get_logger().warning("SAFEGUARD OFF: the planner drives the motor directly")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def permit(self, m):
        try:
            seq, t, v, w, tag = json.loads(m.data)
            self.guard.submit((seq, t, v, w, bytes.fromhex(tag)), self.now())
        except (ValueError, TypeError):
            self.guard.rejected += 1

    def tick(self):
        m = Twist()
        if self.bypass:
            m = self.want
        else:
            now = self.now()
            m.linear.x, m.angular.z = (float(q) for q in self.guard.output(now))
            quiet = self.guard.alarm(now)
            self.alarm.publish(Bool(data=quiet))
            if quiet and not self.alarmed:
                self.get_logger().error("the safety program has gone quiet: robot stopped, please check it")
            self.alarmed = quiet
        self.out.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(MotorNode())
    except KeyboardInterrupt:
        pass
