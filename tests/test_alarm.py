"""If the safety program goes quiet, the motor side must stop the robot and say so."""
import importlib.util
import json
import sys
import types
from pathlib import Path

from provenground.motor import MotorGuard, PermitIssuer

KEY = b"k" * 16
NODE = Path(__file__).resolve().parents[1] / "ros2/provenground_ros/provenground_ros/motor_node.py"


def test_alarm_only_when_permits_stop():
    gate, motor = PermitIssuer(KEY), MotorGuard(KEY, .4)
    assert not motor.alarm(100.0)                       # never started: nothing to report
    for k in range(40):                                 # stopped by the gate, but alive
        assert motor.submit(gate.issue(k * .05, 0.0, 0.0), k * .05)
        assert not motor.alarm(k * .05 + .049)
    last = 39 * .05
    assert motor.output(last + .11) == (0.0, 0.0) and not motor.alarm(last + .11)
    assert motor.alarm(last + .31)
    assert not motor.submit((10 ** 6, last + .32, .4, 0.0, b"x" * 16), last + .32) and motor.alarm(last + .32)     # a fake does not silence it
    assert motor.submit(gate.issue(last + .4, 0.0, 0.0), last + .4) and not motor.alarm(last + .4)


def test_ros_motor_node_publishes_the_alarm(monkeypatch):
    """The node's own logic, with stand-ins for ROS. Not a substitute for running it in ROS."""
    class Msg:
        def __init__(self, data=None):
            self.data, self.linear, self.angular = data, types.SimpleNamespace(x=0.0), types.SimpleNamespace(z=0.0)

    class Node:
        def __init__(self, name): self.sent, self.errors = {}, []
        def declare_parameter(self, name, value): return types.SimpleNamespace(value=value)
        def create_subscription(self, *a): pass
        def create_timer(self, *a): pass
        def create_publisher(self, kind, topic, n):
            return types.SimpleNamespace(publish=lambda m: self.sent.setdefault(topic, []).append(m))
        def get_logger(self): return types.SimpleNamespace(error=self.errors.append, warning=print)

    def module(name, **kw):
        m = types.ModuleType(name)
        m.__dict__.update(kw)
        monkeypatch.setitem(sys.modules, name, m)

    module("rclpy"), module("rclpy.node", Node=Node), module("geometry_msgs"), module("std_msgs"), module("fakepkg", __path__=[])
    module("geometry_msgs.msg", Twist=Msg), module("std_msgs.msg", Bool=Msg, String=Msg)
    module("fakepkg.robot", DEV=types.SimpleNamespace(cruise=.4), KEY=KEY)
    spec = importlib.util.spec_from_file_location("fakepkg.motor_node", NODE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    node, gate, clock = mod.MotorNode(), PermitIssuer(KEY), [0.0]
    node.now = lambda: clock[0]
    seq, t, v, w, tag = gate.issue(0.0, .3, 0.0)
    node.permit(Msg(json.dumps([seq, t, v, w, tag.hex()])))
    for k in range(25):                                 # then the gate hangs
        clock[0] = k * .02
        node.tick()
    speeds, alarms = [m.linear.x for m in node.sent["/cmd_vel"]], [m.data for m in node.sent["/provenground/alarm"]]
    assert speeds[0] == .3 and speeds[-1] == 0.0
    assert not alarms[0] and alarms[-1] and len(node.errors) == 1
