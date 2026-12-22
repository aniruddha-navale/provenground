"""ros2 launch provenground_ros demo.launch.py scene:=stuck_sensor gate:=true gui:=true"""
import json
import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from provenground_ros.robot import TOPICS
from provenground_ros.scenes import SCENES, world


def setup(ctx):
    arg = lambda n: LaunchConfiguration(n).perform(ctx)
    name, gate, gui = arg("scene"), arg("gate") == "true", arg("gui") == "true"
    s = SCENES[name]
    path = os.path.join(tempfile.mkdtemp(), name + ".sdf")
    with open(path, "w") as f:
        f.write(world(name))
    sim = {"use_sim_time": True}
    node = lambda exe, **p: Node(package="provenground_ros", executable=exe, parameters=[{**sim, **p}], output="screen")
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock", "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
              "/true_pose@nav_msgs/msg/Odometry[gz.msgs.Odometry", "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
              "/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"]
    bridge += [f"{t}/gz/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked" for t in TOPICS]
    judge = node("judge", seconds=s.get("seconds", 14.0), out=arg("out"))
    things = [
        ExecuteProcess(cmd=["gz", "sim", "-r"] + ([] if gui else ["-s", "--headless-rendering"]) + [path], output="log"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=bridge, parameters=[sim], output="log"),
        node("rim_driver", fault=json.dumps(s.get("fault", {})), puddle=json.dumps(s.get("puddle", []))),
        node("planner"), node("motor_node", bypass=not gate), judge,
        RegisterEventHandler(OnProcessExit(target_action=judge, on_exit=[EmitEvent(event=Shutdown())])),
    ]
    if gate:
        things += [node("gate_node", freeze_at=float(s.get("freeze_gate", 0.0))), node("person", watch=float(s.get("watch", 0.0)))]
    return things


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value="stuck_sensor", choices=list(SCENES)),
        DeclareLaunchArgument("gate", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("out", default_value="", description="write the judge's result to this JSON file"),
        OpaqueFunction(function=setup),
    ])
