"""Trajectory tracking controllers for a unicycle robot (pure Python, no ROS).

Controllers
-----------
kanayama : Lyapunov-based kinematic tracking law (Kanayama et al., 1990), baseline.
fbsmc    : classical flatness-based sliding mode control (comparison method of the paper).
inh_smc  : finite-time integral nonlinear hyperplane SMC of Rehman et al. (2025),
           with the control law re-derived so that it matches the paper's Theorem 1.
inh_smc_tuned : the same law tuned for a fast return to the reference after a disturbance:
           faster reaching gains, a correction bounded to what the wheels can deliver (with
           anti-windup of the integral), a boundary layer and a damped inverse of N.

The flatness-based controllers act on the flat outputs (x, y), whose dynamics are
    Gamma_ddot = N(theta, v) [v_dot, w]^T + disturbance,
    N = [[cos(theta), -v sin(theta)], [sin(theta), v cos(theta)]].
They compute a virtual acceleration nu = (nu_x, nu_y), map it to [v_dot, w] = N^-1 nu
and integrate v_dot (dynamic extension).
"""

from dataclasses import dataclass
import math

from .trajectories import ReferenceSample


@dataclass
class RobotState:
    """Measured robot state (world frame for the pose, body frame for velocities)."""

    x: float
    y: float
    theta: float
    v: float = 0.0
    w: float = 0.0


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def sign(x: float) -> float:
    return (x > 0.0) - (x < 0.0)


def switching(x: float, boundary_layer: float) -> float:
    """sign(x), or the saturation sat(x / phi) when a boundary layer phi > 0 is used."""
    if boundary_layer > 0.0:
        return max(-1.0, min(1.0, x / boundary_layer))
    return sign(x)


def saturate_diamond(v: float, w: float, v_max: float, half_track: float):
    """Scale (v, w) into the wheel-speed limits |v| + (L/2)|w| <= v_max.

    Both commands are scaled by the same factor, which keeps the path curvature w/v.
    """
    load = abs(v) + half_track * abs(w)
    if load <= v_max or load == 0.0:
        return v, w
    k = v_max / load
    return v * k, w * k


def saturate_box(v: float, w: float, v_max: float, w_max: float):
    """Independent saturation of v and w (what the reference paper does)."""
    return max(-v_max, min(v_max, v)), max(-w_max, min(w_max, w))


class Controller:
    """Common interface: `compute` returns the commanded (v, w)."""

    name = 'base'

    def reset(self, ref: ReferenceSample):
        """Called once before the first `compute`, with the initial reference."""

    def compute(self, dt: float, state: RobotState, ref: ReferenceSample):
        raise NotImplementedError

    def notify_applied(self, v: float, w: float):
        """Called with the command actually sent after saturation (anti-windup)."""


class Kanayama(Controller):
    """v = v_r cos(e3) + kx e1,  w = w_r + v_r (ky e2 + kth sin(e3))."""

    name = 'kanayama'

    def __init__(self, kx: float = 1.0, ky: float = 25.0, kth: float = 10.0):
        self.kx, self.ky, self.kth = kx, ky, kth

    def compute(self, dt, state, ref):
        dx, dy = ref.x - state.x, ref.y - state.y
        c, s = math.cos(state.theta), math.sin(state.theta)
        e1 = c * dx + s * dy
        e2 = -s * dx + c * dy
        e3 = wrap_angle(ref.theta - state.theta)
        v = ref.v * math.cos(e3) + self.kx * e1
        w = ref.w + ref.v * (self.ky * e2 + self.kth * math.sin(e3))
        return v, w


class FlatnessController(Controller):
    """Shared machinery: N^-1 mapping, dynamic extension and anti-windup.

    The angular velocity is w = lat / v, with lat = -sin(theta) nu_x + cos(theta) nu_y.
    Near v = 0 (singularity of N), either |v| is lower-bounded by `v_min` (v_damping = 0,
    as in the paper) or the damped inverse w = lat v / (v^2 + v_damping^2) is used, which
    stays bounded by |lat| / (2 v_damping) and avoids spinning when the robot crosses v = 0.
    """

    def __init__(self, v_min: float = 0.02, v_limit: float = 0.22,
                 use_measured_velocity: bool = True, v_damping: float = 0.0):
        self.v_min = v_min
        self.v_limit = v_limit
        self.use_measured_velocity = use_measured_velocity
        self.v_damping = v_damping
        self.v_state = 0.0

    def reset(self, ref):
        self.v_state = ref.v

    def _virtual_input(self, dt, e, de, dd_ref):
        """Return (nu_x, nu_y) from errors e=(ex, ey), de=(dex, dey) and reference accel."""
        raise NotImplementedError

    def compute(self, dt, state, ref):
        c, s = math.cos(state.theta), math.sin(state.theta)
        v_fb = state.v if self.use_measured_velocity else self.v_state
        e = (state.x - ref.x, state.y - ref.y)
        de = (v_fb * c - ref.vx, v_fb * s - ref.vy)
        nu_x, nu_y = self._virtual_input(dt, e, de, (ref.ax, ref.ay))

        v_dot = c * nu_x + s * nu_y
        lateral = -s * nu_x + c * nu_y
        if self.v_damping > 0.0:
            w = lateral * self.v_state / (self.v_state ** 2 + self.v_damping ** 2)
        else:
            v_den = self.v_state
            if abs(v_den) < self.v_min:
                v_den = self.v_min if v_den >= 0.0 else -self.v_min
            w = lateral / v_den

        self.v_state = max(-self.v_limit, min(self.v_limit, self.v_state + v_dot * dt))
        return self.v_state, w

    def notify_applied(self, v, w):
        self.v_state = v


class FBSMC(FlatnessController):
    """Classical SMC on each double integrator: s = de + lam e,
    nu = dd_ref - lam de - k1 s - k2 sign(s)."""

    name = 'fbsmc'

    def __init__(self, lam: float = 0.5, k1: float = 0.5, k2: float = 0.02,
                 boundary_layer: float = 0.0, **kwargs):
        super().__init__(**kwargs)
        self.lam, self.k1, self.k2 = lam, k1, k2
        self.boundary_layer = boundary_layer

    def _virtual_input(self, dt, e, de, dd_ref):
        nu = []
        for i in range(2):
            s = de[i] + self.lam * e[i]
            nu.append(dd_ref[i] - self.lam * de[i] - self.k1 * s
                      - self.k2 * switching(s, self.boundary_layer))
        return nu


class INHSMC(FlatnessController):
    """Integral nonlinear hyperplane SMC (Rehman et al., 2025), per axis i in {x, y}:

        s_i     = k1 e_i + k2 * int |e_i|^Phi sign(e_i) dt
        sigma_i = s_i + mu |s_i_dot|^beta sign(s_i_dot)

    Control law re-derived to be consistent with the paper's Theorem 1, i.e. such that
        sigma_i_dot = mu beta |s_i_dot|^(beta-1) (-U1 sigma_i - U2 sign(sigma_i) + k1 disturbance):

        nu_i = dd_ref_i - (1/k1) [ k2 Phi |e_i|^(Phi-1) de_i
                                  + (1/(mu beta)) |s_i_dot|^(2-beta) sign(s_i_dot)
                                  + U1 sigma_i + U2 sign(sigma_i) ]

    The last two terms are exactly the paper's switching term (Eq. 21). |e|^(Phi-1) is
    singular at e = 0, so |e| is lower-bounded by `e_eps`.

    With nu_max > 0 (not in the paper), the norm of the correction nu - dd_ref is limited to
    nu_max and the integral of the surface is frozen while the limit is active (anti-windup):
    after a large disturbance the robot comes back with a bounded acceleration instead of
    requesting yaw rates that the wheels cannot follow. With integral_zone > 0 (not in the
    paper), the integral is also frozen while the position error exceeds integral_zone: it
    only compensates small steady errors and does not wind up during a large deviation.
    """

    name = 'inh_smc'

    def __init__(self, k1: float = 3.0, k2: float = 0.1, phi: float = 0.95,
                 mu: float = 1.14, beta: float = 1.28, upsilon1: float = 0.04,
                 upsilon2: float = 0.02, e_eps: float = 1e-4,
                 boundary_layer: float = 0.0, nu_max: float = 0.0,
                 integral_zone: float = 0.0, **kwargs):
        super().__init__(**kwargs)
        if not 0.5 < phi < 1.0:
            raise ValueError('phi must lie in (0.5, 1)')
        if not 1.0 < beta < 2.0:
            raise ValueError('beta must lie in (1, 2)')
        self.k1, self.k2, self.phi = k1, k2, phi
        self.mu, self.beta = mu, beta
        self.u1, self.u2 = upsilon1, upsilon2
        self.e_eps = e_eps
        self.boundary_layer = boundary_layer
        self.nu_max = nu_max
        self.integral_zone = integral_zone
        self.integral = [0.0, 0.0]
        self.last_sigma = [0.0, 0.0]
        self.limited = False

    def reset(self, ref):
        super().reset(ref)
        self.integral = [0.0, 0.0]
        self.limited = False

    def _virtual_input(self, dt, e, de, dd_ref):
        integrate = not self.limited and (self.integral_zone <= 0.0
                                          or math.hypot(*e) < self.integral_zone)
        corrections = []
        for i in range(2):
            pow_e = abs(e[i]) ** self.phi * sign(e[i])
            if integrate:
                self.integral[i] += pow_e * dt
            s = self.k1 * e[i] + self.k2 * self.integral[i]
            s_dot = self.k1 * de[i] + self.k2 * pow_e
            sigma = s + self.mu * abs(s_dot) ** self.beta * sign(s_dot)
            self.last_sigma[i] = sigma
            e_abs = max(abs(e[i]), self.e_eps)
            correction = (self.k2 * self.phi * e_abs ** (self.phi - 1.0) * de[i]
                          + abs(s_dot) ** (2.0 - self.beta) * sign(s_dot) / (self.mu * self.beta)
                          + self.u1 * sigma
                          + self.u2 * switching(sigma, self.boundary_layer))
            corrections.append(-correction / self.k1)
        norm = math.hypot(*corrections)
        self.limited = 0.0 < self.nu_max < norm
        if self.limited:
            corrections = [c * self.nu_max / norm for c in corrections]
        return [dd_ref[i] + corrections[i] for i in range(2)]


class INHSMCTuned(INHSMC):
    """INH-SMC tuned for a fast return to the reference after a disturbance (same law).

    With the paper gains the reaching phase is slow (upsilon1 = 0.04): after a large push the
    robot needs tens of seconds to come back. Here upsilon1 = 1 and k2 = 0.2, with:
      - nu_max = 0.03 m/s^2: bounded correction with anti-windup. Without it, high gains
        diverge in Gazebo, where the yaw rate of the TurtleBot3 can only change at about
        1.2 rad/s^2 (wheel slip): the robot ends up spinning in place;
      - mu = 3 (1.14 in the paper): more weight on s_dot in the hyperplane sigma, i.e. more
        damping, so the robot does not overshoot the reference when it comes back;
      - integral_zone = 0.03 m: the integral only acts near the reference (no windup).
    With the Gazebo actuation model (offline_sim.GAZEBO_ACTUATION), the loop stays stable up
    to upsilon1 = 3 with these settings.
    """

    name = 'inh_smc_tuned'

    def __init__(self, k1=3.0, k2=0.2, mu=3.0, upsilon1=1.0, upsilon2=0.02, boundary_layer=0.02,
                 v_damping=0.03, nu_max=0.03, integral_zone=0.03, **kwargs):
        super().__init__(k1=k1, k2=k2, mu=mu, upsilon1=upsilon1, upsilon2=upsilon2,
                         boundary_layer=boundary_layer, v_damping=v_damping, nu_max=nu_max,
                         integral_zone=integral_zone, **kwargs)


CONTROLLERS = {cls.name: cls for cls in (Kanayama, FBSMC, INHSMC, INHSMCTuned)}


def make_controller(name: str, **params) -> Controller:
    if name not in CONTROLLERS:
        raise ValueError(f"unknown controller '{name}', choose from {sorted(CONTROLLERS)}")
    return CONTROLLERS[name](**params)
