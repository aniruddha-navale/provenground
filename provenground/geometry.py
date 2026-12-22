"""Ray layout of the depth sensor and the path a round robot sweeps."""
import numpy as np


class RayLayout:
    """Depth columns sit on the front rim and look outwards and down, starting straight below the rim."""

    def __init__(self, dev):
        self.dev = dev
        self.az = np.linspace(-np.pi / 2, np.pi / 2, dev.n_az)
        self.el = np.radians(np.linspace(0.0, dev.max_el_deg, dev.n_el))     # 0 = straight down
        self.sin, self.cos, self.tan = np.sin(self.el), np.cos(self.el), np.tan(self.el)
        self.ground_d = dev.sensor_height * self.tan                          # where a ray meets flat ground
        self.ground_r = dev.sensor_height / self.cos
        self.ca, self.sa = np.cos(self.az)[:, None], np.sin(self.az)[:, None]

    def xy(self, d):
        """Robot-frame position of points at horizontal distance d (n_az x n_el) from the rim."""
        rho = self.dev.radius + d
        return rho * self.ca, rho * self.sa


def sweep_distance(x, y, kappa, r):
    """Distance the robot centre travels along an arc of curvature kappa before a disc of radius r
    touches point (x, y). inf if it never does. Points already inside the disc and ahead give 0."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    if abs(kappa) < 1e-3:
        inside = np.abs(y) < r
        s = np.where(inside, x - np.sqrt(np.maximum(r * r - y * y, 0.0)), np.inf)
        s = np.where(inside & (x <= 0), np.inf, s)
        return np.where(np.isfinite(s), np.maximum(s, 0.0), np.inf)
    R = 1.0 / abs(kappa)
    yy = y if kappa > 0 else -y
    rho = np.hypot(x, R - yy)
    c = (R * R + rho * rho - r * r) / np.maximum(2 * R * rho, 1e-9)
    phi = np.arctan2(x, R - yy)
    hit = np.abs(c) <= 1.0
    s = R * (phi - np.arccos(np.clip(c, -1, 1)))
    s = np.where(hit & (x > 0), np.maximum(s, 0.0), np.inf)
    return s
