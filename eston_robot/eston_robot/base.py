"""Protocol-independent chassis control and planar odometry."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Velocity:
    x: float = 0.
    y: float = 0.
    yaw: float = 0.

    def finite(self):
        return all(math.isfinite(value) for value in (self.x, self.y, self.yaw))

    def stationary(self):
        return math.hypot(self.x, self.y) <= .005 and abs(self.yaw) <= .01


STOP = Velocity()


def integrate_pose(pose, velocity, dt):
    x, y, yaw = pose
    turn = velocity.yaw * dt
    mid = yaw + turn / 2
    scale = dt if abs(turn) < 1e-9 else dt * math.sin(turn / 2) / (turn / 2)
    return (x + scale * (velocity.x * math.cos(mid) - velocity.y * math.sin(mid)),
            y + scale * (velocity.x * math.sin(mid) + velocity.y * math.cos(mid)),
            math.remainder(yaw + turn, 2 * math.pi))


@dataclass(frozen=True)
class Feedback:
    received_at: float
    velocity: Velocity
    ready: bool
    estop: bool
    fault: bool
    wheels_stopped: bool | None = None

    def stationary(self):
        return self.velocity.stationary() and self.wheels_stopped is not False


class BaseController:
    """Use feedback and commands in the same local monotonic time domain."""

    def __init__(self, *, linear_limit, lateral_limit, angular_limit,
                 feedback_timeout=.25, command_timeout=.20):
        bounds = (linear_limit, lateral_limit, angular_limit, feedback_timeout, command_timeout)
        if not all(math.isfinite(value) for value in bounds) or (
            min(linear_limit, angular_limit, feedback_timeout, command_timeout) <= 0
            or lateral_limit < 0
        ):
            raise ValueError("invalid chassis limits")
        self.limits = Velocity(linear_limit, lateral_limit, angular_limit)
        self.feedback_timeout = feedback_timeout
        self.command_timeout = command_timeout
        self.pose = (0., 0., 0.)
        self.feedback = None
        self.enabled = False
        self.command = STOP
        self.command_at = None
        self.stop_after = None
        self.still_since = None
        self.still_samples = 0

    def update_feedback(self, sample, now):
        previous = self.feedback
        if not (0 <= now - sample.received_at < self.feedback_timeout
                and sample.velocity.finite()
                and (previous is None or sample.received_at > previous.received_at)):
            return False
        if previous is not None:
            dt = sample.received_at - previous.received_at
            if dt < self.feedback_timeout:
                self.pose = integrate_pose(self.pose, previous.velocity, dt)
            else:
                self.stop(now)
        self.feedback = sample
        if self.enabled and (not sample.ready or sample.estop or sample.fault):
            self.stop(now)
        if self.stop_after is not None and sample.received_at > self.stop_after:
            if sample.stationary() and sample.ready and not sample.estop and not sample.fault:
                if self.still_since is None:
                    self.still_since = sample.received_at
                self.still_samples += 1
            else:
                self.still_since, self.still_samples = None, 0
        return True

    def invalidate_stillness(self):
        self.still_since, self.still_samples = None, 0

    def fresh(self, now):
        return self.feedback is not None and 0 <= now - self.feedback.received_at < self.feedback_timeout

    def healthy(self, now):
        return self.fresh(now) and self.feedback.ready and not self.feedback.estop and not self.feedback.fault

    def enable(self, now):
        if self.enabled or not self.healthy(now) or not self.feedback.stationary():
            return False
        if self.stop_after is not None and not self.stop_confirmed(now):
            return False
        self.enabled = True
        self.command, self.command_at = STOP, None
        self.stop_after = None
        return True

    def stop(self, now):
        self.enabled = False
        self.command, self.command_at = STOP, None
        self.stop_after = now
        self.still_since, self.still_samples = None, 0

    def set_command(self, command, now):
        self.output(now)
        if not self.enabled:
            return False
        if not command.finite() or (self.limits.y == 0 and command.y != 0):
            self.stop(now)
            return False
        self.command = Velocity(
            max(-self.limits.x, min(self.limits.x, command.x)),
            max(-self.limits.y, min(self.limits.y, command.y)),
            max(-self.limits.yaw, min(self.limits.yaw, command.yaw)),
        )
        self.command_at = now
        return True

    def output(self, now):
        if self.enabled and (not self.healthy(now) or
                             (self.command_at is not None and
                              not 0 <= now - self.command_at < self.command_timeout)):
            self.stop(now)
        return self.command if self.enabled else STOP

    def stop_confirmed(self, now):
        return (not self.enabled and self.healthy(now) and self.still_samples >= 3
                and self.feedback.received_at - self.still_since >= .15)


def simulate():
    """Deterministic demonstration with synthetic body-velocity feedback."""
    controller = BaseController(linear_limit=.10, lateral_limit=0., angular_limit=.20)
    velocity = STOP
    for tick in range(21):
        now = tick / 20
        controller.update_feedback(Feedback(now, velocity, True, False, False), now)
        if tick == 0:
            controller.enable(now)
        if tick < 8:
            controller.set_command(Velocity(x=.08), now)
        velocity = controller.output(now)
    return {"platform": "simulation", "odom_xy_yaw": controller.pose,
            "enabled": controller.enabled, "stop_confirmed": controller.stop_confirmed(now)}
