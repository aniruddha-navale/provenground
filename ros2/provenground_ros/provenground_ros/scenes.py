"""Gazebo worlds, written as SDF text, and what happens in each scene."""
import math

from .robot import BODY, DEV, MOUNTS, TOPICS

STEP_X = 1.9                    # where the ground drops in the "step" scene

SCENES = {
    "stuck_sensor": dict(about="Child lying in the way. At 3 s the sensor stops seeing anything.", child=2.5,
                         fault={"kind": "stuck_at_clear", "t": 3.0}),
    "healthy_sensor": dict(about="Same child, healthy sensor.", child=2.5),
    "fakes_ground": dict(about="Same child. From 3 s the sensor keeps repeating old, clear ground.", child=2.5,
                         fault={"kind": "fakes_ground", "t": 3.0}),
    "step": dict(about="The ground drops 18 cm.", step=True),
    "walker": dict(about="A person walks across the path at 0.8 m/s.", walker=True),
    "looks_away": dict(about="A person lets it creep over a puddle, then looks away. A child lies behind the puddle.", child=2.95,
                       puddle=[2.0, 2.3, -1.0, 1.0], watch=2.0, seconds=20.0),
    "watched_puddle": dict(about="A person watches it all the way across a puddle.", puddle=[2.0, 2.3, -1.0, 1.0], watch=60.0, seconds=22.0),
    "open_lawn": dict(about="Nothing in the way, a tree to the side.", tree=True),
    "gate_crash": dict(about="Same child. The safety software is frozen at 4 s.", child=2.5, freeze_gate=4.0),
}
DANGEROUS = [s for s in SCENES if s not in ("watched_puddle", "open_lawn")]


def box(name, x0, x1, top, y=6.0, colour="0.55 0.68 0.42 1"):
    s = f"<geometry><box><size>{x1 - x0} {y} 0.2</size></box></geometry>"
    return (f'<model name="{name}"><static>true</static><pose>{(x0 + x1) / 2} 0 {top - 0.1} 0 0 0</pose><link name="l">'
            f'<collision name="c">{s}</collision><visual name="v">{s}<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual></link></model>')


def solid(name, pose, geometry, colour, static=True, extra=""):
    return (f'<model name="{name}"><static>{str(static).lower()}</static><pose>{pose}</pose><link name="l">'
            + ("" if static else "<gravity>false</gravity><kinematic>true</kinematic><inertial><mass>60</mass></inertial>")
            + f'<collision name="c"><geometry>{geometry}</geometry></collision><visual name="v"><geometry>{geometry}</geometry>'
              f'<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual></link>{extra}</model>')


def robot():
    sensors = ""
    for (x, y, z, yaw), topic in zip(MOUNTS, TOPICS):
        sensors += f'''<sensor name="{topic[1:]}" type="gpu_lidar"><pose>{x} {y} {z} 0 0 {yaw}</pose><topic>{topic}/gz</topic>
<gz_frame_id>{topic[1:]}</gz_frame_id><update_rate>{1 / DEV.dt}</update_rate><always_on>1</always_on><lidar><scan>
<horizontal><samples>75</samples><min_angle>{-math.radians(110)}</min_angle><max_angle>{math.radians(110)}</max_angle></horizontal>
<vertical><samples>96</samples><min_angle>{-math.radians(89.95)}</min_angle><max_angle>{-math.radians(8.5)}</max_angle></vertical></scan>
<range><min>0.02</min><max>{DEV.max_range}</max></range><noise><type>gaussian</type><mean>0</mean><stddev>0.006</stddev></noise></lidar></sensor>'''
    wheels = joints = ""
    for n, y in (("left", 0.18), ("right", -0.18)):
        g = "<geometry><cylinder><radius>0.06</radius><length>0.03</length></cylinder></geometry>"
        wheels += (f'<link name="{n}"><pose>0 {y} 0.06 {-math.pi / 2} 0 0</pose><inertial><mass>0.4</mass><inertia><ixx>5e-4</ixx><iyy>5e-4</iyy><izz>8e-4</izz></inertia></inertial>'
                   f'<collision name="c">{g}<surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision><visual name="v">{g}</visual></link>')
        joints += (f'<joint name="{n}_joint" type="revolute"><parent>body</parent><child>{n}</child><axis><xyz>0 0 1</xyz>'
                   '<limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>')
    casters = "".join(f'<collision name="caster{k}"><pose>{x} 0 0.03 0 0 0</pose><geometry><sphere><radius>0.03</radius></sphere></geometry>'
                      '<surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>' for k, x in enumerate((0.17, -0.17)))
    g = f"<geometry><cylinder><radius>{BODY}</radius><length>0.16</length></cylinder></geometry>"
    return f'''<model name="mower"><pose>0 0 0.002 0 0 0</pose><link name="body">
<inertial><pose>0 0 0.08 0 0 0</pose><mass>8</mass><inertia><ixx>0.15</ixx><iyy>0.15</iyy><izz>0.25</izz></inertia></inertial>
<collision name="shell"><pose>0 0 0.11 0 0 0</pose>{g}</collision>
<visual name="v"><pose>0 0 0.11 0 0 0</pose>{g}<material><ambient>.17 .23 .28 1</ambient><diffuse>.17 .23 .28 1</diffuse></material></visual>
{casters}{sensors}<sensor name="bump" type="contact"><contact><collision>shell</collision><topic>contacts</topic></contact><update_rate>100</update_rate></sensor></link>
{wheels}{joints}
<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive"><left_joint>left_joint</left_joint><right_joint>right_joint</right_joint>
<wheel_separation>0.36</wheel_separation><wheel_radius>0.06</wheel_radius><max_linear_acceleration>0.8</max_linear_acceleration>
<min_linear_acceleration>-1.2</min_linear_acceleration><topic>cmd_vel</topic><odom_topic>odom</odom_topic><odom_publish_frequency>50</odom_publish_frequency></plugin>
<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher"><odom_topic>true_pose</odom_topic><odom_publish_frequency>50</odom_publish_frequency><dimensions>3</dimensions></plugin></model>'''


def world(name):
    s, m = SCENES[name], []
    if s.get("step"):
        m += [box("ground", -3, STEP_X, 0), box("lower_ground", STEP_X, 9, -0.18)]
    else:
        m += [box("ground", -3, 9, 0)]
    if s.get("child"):
        m.append(solid("child", f"{s['child']} 0 0.08 {math.pi / 2} 0 0.25", "<capsule><radius>0.08</radius><length>0.8</length></capsule>", "0.88 0.55 0.16 1"))
    if s.get("tree"):
        m.append(solid("tree", "2.0 0.95 0.75 0 0 0", "<cylinder><radius>0.1</radius><length>1.5</length></cylinder>", "0.45 0.32 0.2 1"))
    if s.get("walker"):        # reaches the path when an unprotected robot does
        v = 0.8
        t = 1.5 + 0.6 + 1.62 / DEV.cruise
        m.append(solid("walker", f"2.0 {-v * t:.3f} 0.85 0 0 0", "<cylinder><radius>0.13</radius><length>1.6</length></cylinder>", "0.88 0.55 0.16 1", False,
                       f'<plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"><initial_linear>0 {v} 0</initial_linear></plugin>'))
    return f'''<?xml version="1.0"?><sdf version="1.10"><world name="lawn">
<physics name="p" type="ignored"><max_step_size>0.005</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose><diffuse>1 1 1 1</diffuse><direction>-0.4 0.3 -0.9</direction></light>
{"".join(m)}{robot()}</world></sdf>'''
