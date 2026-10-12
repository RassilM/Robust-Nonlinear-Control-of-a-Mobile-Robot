"""Reference trajectories for the flat outputs (x, y) of a unicycle robot.

Every trajectory provides analytic position, velocity and acceleration, which the
flatness-based controllers need. Trajectories are expressed in the world frame and
normalized so that they start at the origin with a heading of 0 rad: the robot is
spawned at the origin facing +x, so the odometry frame and the world frame coincide.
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
    """Base class: subclasses implement `_raw(t)` returning (x, y, vx, vy, ax, ay)."""

    name = 'base'

    def __init__(self, period: float):
        if period <= 0.0:
            raise ValueError('period must be positive')
        self.period = period
        self.omega = 2.0 * math.pi / period
        x0, y0, vx0, vy0, _, _ = self._raw(0.0)
        self._x0, self._y0 = x0, y0
        heading0 = math.atan2(vy0, vx0)
        self._c, self._s = math.cos(-heading0), math.sin(-heading0)

    def _raw(self, t: float):
        raise NotImplementedError

    def _rotate(self, x: float, y: float):
        return self._c * x - self._s * y, self._s * x + self._c * y

    def sample(self, t: float) -> ReferenceSample:
        x, y, vx, vy, ax, ay = self._raw(t)
        px, py = self._rotate(x - self._x0, y - self._y0)
        vx, vy = self._rotate(vx, vy)
        ax, ay = self._rotate(ax, ay)
        return ReferenceSample(px, py, vx, vy, ax, ay)


class Circle(Trajectory):
    """Circle of given radius, travelled counter-clockwise."""

    name = 'circle'

    def __init__(self, radius: float = 1.0, period: float = 62.83):
        self.radius = radius
        super().__init__(period)

    def _raw(self, t):
        r, w = self.radius, self.omega
        u = w * t
        return (r * math.sin(u), r * (1.0 - math.cos(u)),
                r * w * math.cos(u), r * w * math.sin(u),
                -r * w * w * math.sin(u), r * w * w * math.cos(u))


class FigureEight(Trajectory):
    """Lemniscate of Gerono with lobes along y, starting at its top point.

    x = (A/2) sin(2u), y = A (cos(u) - 1). Speed lies in [0.66, 1.41] * A * omega,
    so it never vanishes (no singularity of the flatness-based controllers).
    """

    name = 'figure8'

    def __init__(self, amplitude: float = 1.5, period: float = 90.0):
        self.amplitude = amplitude
        super().__init__(period)

    def _raw(self, t):
        a, w = self.amplitude, self.omega
        u = w * t
        return (0.5 * a * math.sin(2 * u), a * (math.cos(u) - 1.0),
                a * w * math.cos(2 * u), -a * w * math.sin(u),
                -2.0 * a * w * w * math.sin(2 * u), -a * w * w * math.cos(u))


class Lissajous(Trajectory):
    """Lissajous curve with frequency ratio 2:3 (speed never vanishes)."""

    name = 'lissajous'

    def __init__(self, amplitude_x: float = 1.2, amplitude_y: float = 0.8,
                 period: float = 157.0):
        self.amplitude_x = amplitude_x
        self.amplitude_y = amplitude_y
        super().__init__(period)

    def _raw(self, t):
        ax_, ay_, w = self.amplitude_x, self.amplitude_y, self.omega
        u = w * t
        return (ax_ * math.sin(2 * u), ay_ * math.sin(3 * u),
                2 * ax_ * w * math.cos(2 * u), 3 * ay_ * w * math.cos(3 * u),
                -4 * ax_ * w * w * math.sin(2 * u), -9 * ay_ * w * w * math.sin(3 * u))


TRAJECTORIES = {cls.name: cls for cls in (Circle, FigureEight, Lissajous)}


def make_trajectory(name: str, **params) -> Trajectory:
    """Build a trajectory by name, ignoring parameters that are left at 0 or None."""
    if name not in TRAJECTORIES:
        raise ValueError(f"unknown trajectory '{name}', choose from {sorted(TRAJECTORIES)}")
    kwargs = {k: v for k, v in params.items() if v not in (None, 0, 0.0)}
    return TRAJECTORIES[name](**kwargs)
