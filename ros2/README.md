# Proven Ground in ROS 2 and Gazebo

The same gate as ROS 2 nodes, driving a mower in Gazebo's physics with Gazebo's depth sensors. Results: [docs/GAZEBO.md](../docs/GAZEBO.md).

```mermaid
flowchart LR
    PL[planner<br/>untrusted] -->|/cmd_vel_request| G[gate_node]
    GZ[Gazebo<br/>3 depth sensors] --> D[rim_driver<br/>emitter switch, faults] -->|/rim_*/points| G
    G -->|/provenground/dark| D
    P[person<br/>or a gamepad] -->|/person| G
    G -->|/provenground/permit| M[motor_node<br/>separate process] -->|/cmd_vel| GZ
    GZ -->|contacts, true pose| J[judge]
```

The gate and the motor guard are separate programs. If the gate crashes or hangs, its permits run out after 0.1 s and the motor node sends zero.
After 0.3 s it also publishes `true` on `/provenground/alarm`, so a buzzer or phone can call someone.

## Set up

On Ubuntu 24.04 with ROS 2 Jazzy: `sudo apt install ros-jazzy-ros-gz`. Without ROS, on Linux:

```bash
micromamba create -f ros2/environment.yml && micromamba activate provenground-ros
```

Then, from the repository root:

```bash
pip install --no-deps -e .
mkdir -p ~/pg_ws/src && ln -s "$PWD/ros2/provenground_ros" ~/pg_ws/src/
cd ~/pg_ws && colcon build && source install/setup.bash
```

## Run

```bash
ros2 launch provenground_ros demo.launch.py scene:=stuck_sensor               # with the gate
ros2 launch provenground_ros demo.launch.py scene:=stuck_sensor gate:=false   # without it
ros2 launch provenground_ros demo.launch.py scene:=step gui:=true             # watch it in Gazebo
```

Scenes: `stuck_sensor`, `healthy_sensor`, `fakes_ground`, `step`, `walker`, `looks_away`, `watched_puddle`, `open_lawn`, `gate_crash`.
All of them, with and without the gate: `python ros2/run_scenes.py`.

## Put it on your robot

1. In `robot.py`, set the footprint, top speed, braking, delay and where each depth sensor sits. Measure the braking and the delay.
2. Publish each depth sensor as a `PointCloud2` in its own frame. Any sensor will do, as long as together they see the ground from the front rim outwards.
   Directions in which nothing comes back count as unproven, so a missing or badly placed sensor makes the robot stop.
3. Make the sensor driver switch its emitter off for the scan named on `/provenground/dark`.
4. Send your planner's output to `/cmd_vel_request` and run `motor_node` next to the motor controller.
5. Change the demo key.

## What is not real here

Gazebo's sensor has no emitter and never breaks, so `rim_driver` adds the switch, the faults and the puddle. The person is a script. The sensors are ideal
apart from 6 mm of noise. Running with a window (`gui:=true`) has not been tested, because these runs were made on a machine without a screen.
