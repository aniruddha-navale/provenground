"""An untrusted planner with one idea: straight on, full speed, whatever is there."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from .robot import DEV


class Planner(Node):
    def __init__(self):
        super().__init__("planner")
        self.pub = self.create_publisher(Twist, "/cmd_vel_request", 10)
        self.create_timer(0.05, self.tick)

    def tick(self):
        m = Twist()
        if self.get_clock().now().nanoseconds > 1.5e9:
            m.linear.x = DEV.cruise
        self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(Planner())
    except KeyboardInterrupt:
        pass
