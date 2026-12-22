"""The Gazebo mower: what the gate is told about it, and where its depth sensors sit."""
import math
from dataclasses import replace

from provenground.config import MOWER

# Gazebo, the bridge and the nodes add delay on top of the 0.10 s assumed in the plain simulator.
# The footprint reaches out to the sensors, which stick out 3 cm from the 0.25 m body.
BODY = MOWER.radius
DEV = replace(MOWER, latency=0.15, radius=BODY + 0.03)
RIM = DEV.radius
MOUNTS = [(RIM * math.cos(a), RIM * math.sin(a), DEV.sensor_height, a) for a in (-math.pi / 3, 0.0, math.pi / 3)]
TOPICS = ["/rim_right", "/rim_front", "/rim_left"]
SCAN_DT = DEV.dt
KEY = b"demo key, replace on a real robot"
