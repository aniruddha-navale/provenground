"""Turn point clouds from any downward-looking depth sensors into the scan the gate expects.

Every point is re-expressed as if seen from the rim of the robot. A direction in which no point came back stays
silent, and the gate treats silence as unproven. So a missing, crooked or badly placed sensor makes the robot
stop. It cannot make it drive.
"""
import math

import numpy as np

from provenground.geometry import RayLayout


class CloudToScan:
    def __init__(self, dev, mounts):
        """mounts: one (x, y, z, yaw) per sensor, in the robot frame."""
        self.dev, self.rays, self.mounts = dev, RayLayout(dev), mounts

    def to_base(self, k, p):
        x, y, z, yaw = self.mounts[k]
        c, s = math.cos(yaw), math.sin(yaw)
        return np.column_stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1], z + p[:, 2]])

    def scan(self, clouds):
        d, R = self.dev, self.rays
        out = np.full((d.n_az, d.n_el), np.inf)
        pts = [self.to_base(k, p[np.isfinite(p).all(axis=1)]) for k, p in enumerate(clouds) if len(p)]
        if not pts:
            return out
        p = np.vstack(pts)
        az = np.arctan2(p[:, 1], p[:, 0])
        D = np.maximum(np.hypot(p[:, 0], p[:, 1]) - d.radius, 0.0)
        below = np.maximum(d.sensor_height - p[:, 2], 1e-3)
        th = np.arctan2(D, below)
        i = np.rint((az - R.az[0]) / (R.az[1] - R.az[0])).astype(int)
        j = np.rint(th / (R.el[1] - R.el[0])).astype(int)
        ok = (i >= 0) & (i < d.n_az) & (j >= 0) & (j < d.n_el)
        i, j, below, z = i[ok], j[ok], below[ok], p[ok, 2]
        order = np.argsort(np.abs(z), kind="stable")        # the least ground-like point in a cell wins
        out[i[order], j[order]] = below[order] / R.cos[j[order]]
        return out


def read_xyz(msg):
    """x, y, z of a PointCloud2 as an n x 3 array, without extra dependencies."""
    n = msg.width * msg.height
    if n == 0 or not msg.data:
        return np.zeros((0, 3))
    off = {f.name: f.offset for f in msg.fields}
    raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(n, msg.point_step)
    end = ">f4" if msg.is_bigendian else "<f4"
    return np.column_stack([raw[:, off[a]:off[a] + 4].copy().view(end)[:, 0] for a in "xyz"]).astype(float)


def write_xyz(like, p):
    """A PointCloud2 with the header of another one and new points."""
    from sensor_msgs.msg import PointCloud2, PointField
    m = PointCloud2()
    m.header, m.height, m.width, m.is_dense = like.header, 1, len(p), True
    m.fields = [PointField(name=a, offset=4 * k, datatype=PointField.FLOAT32, count=1) for k, a in enumerate("xyz")]
    m.point_step, m.row_step = 12, 12 * len(p)
    m.data = np.asarray(p, "<f4").tobytes()
    return m
