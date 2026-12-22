"""Every number the gate relies on, in one place. Values are configured for simulation, not measured."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Device:
    name: str = "mower"
    radius: float = 0.25          # m, round footprint
    cruise: float = 0.40          # m/s
    max_curvature: float = 2.0    # 1/m
    sensor_height: float = 0.28   # m
    n_az: int = 37                # depth columns spread over the front half of the rim
    n_el: int = 48                # rays per column, from straight down to 80 degrees up from vertical
    max_el_deg: float = 80.5
    max_range: float = 4.0        # m
    dt: float = 0.05              # s, control tick
    # what the gate assumes about the machine
    brake: float = 1.0            # m/s^2
    latency: float = 0.10         # s, command to wheel
    margin: float = 0.08          # m, kept free after a full stop
    side_margin: float = 0.04     # m, added to each side of the path
    walk_speed: float = 1.2       # m/s, anything raised may come towards us this fast
    still_time: float = 1.0       # s, how long a thing must stay put before we creep past it
    vanish_wait: float = 3.0      # s to stay put after something very close slips out of view
    creep: float = 0.15           # m/s, beside a raised object or while a person guides it
    notice: float = 0.90          # m, a person is told once the path is unproven closer than this
    # ground test: a return counts as ground if its height is within tol0 + tol1 * distance
    tol0: float = 0.030           # m
    tol1: float = 0.030
    # sensor liveness ("blink") test
    blink_min: int = 3            # ticks between emitter-off checks, drawn at random
    blink_max: int = 6
    dark_fraction: float = 0.5    # more than this share of silent rays means the sensor itself failed


MOWER = Device()
VACUUM = Device(name="vacuum", radius=0.17, cruise=0.30, creep=0.10, notice=0.60, sensor_height=0.09, margin=0.05,
                side_margin=0.02, tol0=0.012, tol1=0.030, max_el_deg=85.0)
PROFILES = {"mower": MOWER, "vacuum": VACUUM}
