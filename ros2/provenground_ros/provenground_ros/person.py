"""A scripted person. Answers after `react` seconds, then watches for `watch` seconds and looks away."""
import json

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String


class Person(Node):
    def __init__(self):
        super().__init__("person")
        self.react = float(self.declare_parameter("react", 1.5).value)
        self.watch = float(self.declare_parameter("watch", 0.0).value)      # 0: nobody is there
        self.asked, self.state, self.n = None, "", 0
        self.create_subscription(String, "/provenground/state", self.see, 10)
        self.pub = self.create_publisher(Joy, "/person", 10)
        self.create_timer(0.05, self.tick)

    def see(self, m):
        self.state = json.loads(m.data)["state"]
        if self.state == "ASKING" and self.asked is None:
            self.asked = self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        hold = self.asked is not None and self.react < t - self.asked < self.react + self.watch
        self.n += 1
        clear = hold and self.state == "ASKING" and self.n % 6 < 3
        self.pub.publish(Joy(buttons=[int(hold), int(clear), 0, 0]))


def main():
    rclpy.init()
    try:
        rclpy.spin(Person())
    except KeyboardInterrupt:
        pass
