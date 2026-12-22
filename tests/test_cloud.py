"""The point cloud adapter of the ROS 2 package. Needs no ROS."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1] / "ros2" / "provenground_ros"))
from provenground_ros.cloud import CloudToScan  # noqa: E402
from provenground_ros.robot import DEV, MOUNTS  # noqa: E402

from provenground.gate import DROP, GROUND, RAISED, SILENT, Gate  # noqa: E402

C = CloudToScan(DEV, MOUNTS)


def clouds(height=lambda x, y: 0.0, skip=()):
    """What the three sensors see over ground of the given height (robot frame), without occlusion."""
    az, el = np.meshgrid(np.radians(np.linspace(-110, 110, 75)), np.radians(np.linspace(0.05, 81.5, 96)))
    rng, out = np.random.default_rng(0), []
    for k in range(3):
        r = DEV.sensor_height / np.cos(el) + rng.normal(0, 0.006, el.shape)
        p = np.column_stack([(r * np.sin(el) * np.cos(az)).ravel(), (r * np.sin(el) * np.sin(az)).ravel(), (-r * np.cos(el)).ravel()])
        b = C.to_base(k, p)
        z = np.array([height(x, y) for x, y in b[:, :2]])
        f = (DEV.sensor_height - z) / DEV.sensor_height
        out.append(np.zeros((0, 3)) if k in skip else p * f[:, None])
    return out


def labels(c):
    return Gate(DEV, 0).classify(C.scan(c))[0]


def test_flat_ground_is_fully_proven():
    assert (labels(clouds()) == GROUND).all()


def test_low_object_and_drop():
    near = lambda x, y: 0.5 < x < 0.7 and abs(y) < 0.1
    assert (labels(clouds(lambda x, y: 0.07 * near(x, y))) == RAISED).any()
    assert (labels(clouds(lambda x, y: -0.18 * (x > 0.6))) == DROP).any()


def test_a_dead_sensor_leaves_silence_and_the_gate_stops():
    lab = labels(clouds(skip=(1,)))
    assert (lab == SILENT).any()
    g = Gate(DEV, 0)
    s = C.scan(clouds(skip=(1,)))
    assert g.check(0.0, s, 0.4, 0.0, 0.0).v == 0


def test_no_points_at_all():
    assert (labels([np.zeros((0, 3))] * 3) == SILENT).all()
