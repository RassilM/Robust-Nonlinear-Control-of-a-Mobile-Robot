"""Delay predictor: control the pose the real robot will have, not the measured one.

On the real robot a command only acts about 0.21 s after it is sent (motor firmware), and the
odometry pose reaches the PC about 0.03 s after it was measured: 0.24 s in total, plus a
first-order lag of about 0.09 s of the wheel velocities (open-loop identification on the pose
of the odometry: 215-250 ms and 90-100 ms). The controller reacts to an error that is already
0.24 s old, which makes it overshoot and oscillate, the more so when the measured pose is noisy.

Like a Smith predictor, the measured pose (the robot at t - measurement_delay) is propagated with
the unicycle model up to t + lead, lead = delay - measurement_delay, the instant at which the
command computed now starts to act. The velocities used over that interval are the ones the robot
really has: the commands already sent, delayed by lead and filtered by the lag. The controller
then compares this predicted pose, and the predicted velocities, with the reference at t + lead.
Nothing changes when the model is exact except that the delay leaves the loop; the prediction
only uses commands, so it adds no noise to the measured pose.
"""

import bisect
import math

from .controllers import RobotState


class DelayPredictor:

    def __init__(self, delay: float, measurement_delay: float = 0.03, lag: float = 0.09,
                 step: float = 0.01):
        if delay < 0.0 or measurement_delay < 0.0 or lag < 0.0 or step <= 0.0:
            raise ValueError('delay, measurement_delay and lag must be >= 0, step > 0')
        self.delay = delay
        self.measurement_delay = min(measurement_delay, delay)
        self.lag = lag
        self.step = step
        self.times, self.commands = [], []      # time each command was sent, (v, w)

    @property
    def lead(self) -> float:
        """Time between sending a command and the robot starting to follow it [s]."""
        return self.delay - self.measurement_delay

    def reset(self):
        self.times, self.commands = [], []

    def record(self, t: float, v: float, w: float):
        """Command (v, w) sent at time t."""
        self.times.append(t)
        self.commands.append((v, w))
        horizon = self.delay + 6.0 * self.lag + 1.0
        while len(self.times) > 1 and self.times[1] < t - horizon:
            del self.times[0], self.commands[0]

    def _command_at(self, s: float):
        """Last command sent at or before time s (the robot is at rest before the first one)."""
        i = bisect.bisect_right(self.times, s)
        return self.commands[i - 1] if i else (0.0, 0.0)

    def predict(self, t: float, state: RobotState) -> RobotState:
        """Pose at t + lead from the pose measured at time t (taken at t - measurement_delay)."""
        if self.delay <= 0.0:
            return state
        lead = self.lead
        t_meas = t - self.measurement_delay
        s = t_meas - 6.0 * self.lag             # start the lag filter early enough to settle
        v, w = self._command_at(s - lead)
        x, y, th = state.x, state.y, state.theta
        end = t + lead
        while s < end - 1e-9:
            h = min(self.step, end - s)
            cv, cw = self._command_at(s - lead)
            a = h / (self.lag + h) if self.lag > 0.0 else 1.0
            v += a * (cv - v)
            w += a * (cw - w)
            seg = s + h - max(s, t_meas)        # part of this step after the measurement
            if seg > 0.0:
                mid = th + 0.5 * w * seg
                x += v * seg * math.cos(mid)
                y += v * seg * math.sin(mid)
                th += w * seg
            s += h
        th = math.atan2(math.sin(th), math.cos(th))
        # velocities at t + lead too: with the measured (old) velocity, a controller using it
        # (use_measured_velocity) would mix the predicted pose with a velocity 0.24 s old
        return RobotState(x, y, th, v, w)
