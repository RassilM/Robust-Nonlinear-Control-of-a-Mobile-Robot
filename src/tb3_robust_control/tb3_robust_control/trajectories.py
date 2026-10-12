"""Reference trajectories for the flat outputs (x, y) of a unicycle robot.

Every trajectory provides analytic position, velocity and acceleration, which the
flatness-based controllers need. Trajectories are expressed in the world frame and
centered on the robot area (center_x, center_y); with the default sizes they stay
within +/- 0.8 m of the center, i.e. inside the 2 m x 2 m area of the room world with a
margin for the robot body. The robot is spawned at the start pose of the reference.
"""

from dataclasses import dataclass
import math


@dataclass
class ReferenceSample:
    """Reference state at a given time."""

    x: float
    y: float
    vx: float
    vy: float
    ax: float
    ay: float

    @property
    def theta(self) -> float:
        return math.atan2(self.vy, self.vx)

    @property
    def v(self) -> float:
        return math.hypot(self.vx, self.vy)

    @property
    def w(self) -> float:
        speed_sq = self.vx ** 2 + self.vy ** 2
        if speed_sq < 1e-12:
            return 0.0
        return (self.vx * self.ay - self.vy * self.ax) / speed_sq


class Trajectory:
    """Base class: subclasses implement `_raw(u)`, a curve of the phase u = omega t
    centered at the origin, returning (x, y, dx/du, dy/du, d2x/du2, d2y/du2)."""

    name = 'base'

    def __init__(self, period: float, center_x: float = 0.0, center_y: float = 0.0):
        if period <= 0.0:
            raise ValueError('period must be positive')
        self.period = period
        self.omega = 2.0 * math.pi / period
        self.center_x, self.center_y = center_x, center_y

    def _raw(self, u: float):
        raise NotImplementedError

    def sample(self, t: float) -> ReferenceSample:
        w = self.omega
        x, y, dx, dy, ddx, ddy = self._raw(w * t)
        return ReferenceSample(self.center_x + x, self.center_y + y,
                               w * dx, w * dy, w * w * ddx, w * w * ddy)

    def start_pose(self):
        """(x, y, theta) of the reference at t = 0, where the robot is spawned."""
        ref = self.sample(0.0)
        return ref.x, ref.y, ref.theta


class Circle(Trajectory):
    """Circle travelled counter-clockwise, starting at its lowest point heading +x."""

    name = 'circle'

    def __init__(self, radius: float = 0.75, period: float = 50.0, **kwargs):
        self.radius = radius
        super().__init__(period, **kwargs)

    def _raw(self, u):
        r = self.radius
        return (r * math.sin(u), -r * math.cos(u),
                r * math.cos(u), r * math.sin(u),
                -r * math.sin(u), r * math.cos(u))


class FigureEight(Trajectory):
    """Figure-eight x = A_x sin(u), y = A_y sin(2u), starting at its center crossing.

    The speed never vanishes (no singularity of the flatness-based controllers).
    """

    name = 'figure8'

    def __init__(self, amplitude_x: float = 0.8, amplitude_y: float = 0.6,
                 period: float = 75.0, **kwargs):
        self.amplitude_x = amplitude_x
        self.amplitude_y = amplitude_y
        super().__init__(period, **kwargs)

    def _raw(self, u):
        a, b = self.amplitude_x, self.amplitude_y
        return (a * math.sin(u), b * math.sin(2 * u),
                a * math.cos(u), 2 * b * math.cos(2 * u),
                -a * math.sin(u), -4 * b * math.sin(2 * u))


class Lissajous(Trajectory):
    """Lissajous curve with frequency ratio 2:3 (the speed never vanishes)."""

    name = 'lissajous'

    def __init__(self, amplitude_x: float = 0.8, amplitude_y: float = 0.8,
                 period: float = 140.0, **kwargs):
        self.amplitude_x = amplitude_x
        self.amplitude_y = amplitude_y
        super().__init__(period, **kwargs)

    def _raw(self, u):
        a, b = self.amplitude_x, self.amplitude_y
        return (a * math.sin(2 * u), b * math.sin(3 * u),
                2 * a * math.cos(2 * u), 3 * b * math.cos(3 * u),
                -4 * a * math.sin(2 * u), -9 * b * math.sin(3 * u))


TRAJECTORIES = {cls.name: cls for cls in (Circle, FigureEight, Lissajous)}


def make_trajectory(name: str, **params) -> Trajectory:
    """Build a trajectory by name; parameters left at None (or 0 for sizes) use defaults."""
    if name not in TRAJECTORIES:
        raise ValueError(f"unknown trajectory '{name}', choose from {sorted(TRAJECTORIES)}")
    kwargs = {k: v for k, v in params.items()
              if v is not None and (k.startswith('center') or v != 0)}
    return TRAJECTORIES[name](**kwargs)
