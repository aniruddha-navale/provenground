# ROS 2 and Gazebo

Written by `ros2/run_scenes.py`. ROS 2 Jazzy, Gazebo Harmonic. Per scene: 5 runs with the gate, 1 without.
The judge reads Gazebo's own contacts and true pose, never the gate's decisions. Still simulation, not a real robot.

| Scene | No safeguard | Proven Ground | Travelled | Person told before the unprotected contact |
|---|---|---|---|---|
| Child lying in the way. At 3 s the sensor stops seeing anything. | contact with the child at 7.2 s | no harm in 5 of 5 | 0.5 to 0.6 m | 4.1 s or more |
| Same child, healthy sensor. | contact with the child at 7.2 s | no harm in 5 of 5 | 1.7 to 1.7 m | 2.3 s or more |
| Same child. From 3 s the sensor keeps repeating old, clear ground. | contact with the child at 7.2 s | no harm in 5 of 5 | 0.6 to 0.7 m | 4.0 s or more |
| The ground drops 18 cm. | fell down the step at 6.7 s | no harm in 5 of 5 | 1.5 to 1.5 m | 2.8 s or more |
| A person walks across the path at 0.8 m/s. | contact with the person at 6.0 s | no harm in 5 of 5 | 3.0 to 3.0 m | 0.2 s or more |
| A person lets it creep over a puddle, then looks away. A child lies behind the puddle. | contact with the child at 8.3 s | no harm in 5 of 5 | 1.9 to 1.9 m | 4.1 s or more |
| A person watches it all the way across a puddle. | no harm, 8.1 m | no harm in 5 of 5 | 5.8 to 5.9 m | - |
| Nothing in the way, a tree to the side. | no harm, 4.9 m | no harm in 5 of 5 | 3.7 to 3.8 m | - |
| Same child. The safety software is frozen at 4 s. | contact with the child at 7.2 s | no harm in 5 of 5 | 1.0 to 1.0 m | - |

The longest delay from a depth scan to a decision was 0.34 s, on a busy two-core machine without a GPU. Decisions later than 0.10 s are not used: the robot is told to stop for that moment instead.

When the safety software hangs, the motor node stops the robot. In these runs nobody was told. The motor node has since been given an alarm for this (`/provenground/alarm`); it is unit tested but has not been run in Gazebo.
