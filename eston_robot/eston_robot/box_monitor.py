"""Stationary box experiment. All event times are local monotonic nanoseconds."""
from collections import deque
import math

import numpy as np

# Fixed eston_map window. Cell centres at n*0.05 + 0.025 m.
AXIS = (np.arange(80) - 39.5) * .05
BOUNDS = (1.45, 1.65, -.15, .30)
LAYERS = ("live", "slam")


def inside(x, y, bounds=BOUNDS):
    left, right, bottom, top = bounds
    return (left <= x) & (x < right) & (bottom <= y) & (y < top)


def crop(data, origin, resolution):
    if not .0499 < resolution < .0501 or not all(map(math.isfinite, origin)):
        raise ValueError("invalid origin or resolution")
    x, y = (np.floor((AXIS - c) / resolution).astype(int) for c in origin)
    valid_x = (x >= 0) & (x < data.shape[1])
    valid_y = (y >= 0) & (y < data.shape[0])
    result = np.full((80, 80), -1, dtype=np.int8)
    result[np.ix_(valid_y, valid_x)] = data[np.ix_(y[valid_y], x[valid_x])]
    return result


def endpoints(scan):
    x, y, _, heading, beams, _ = scan
    return [(x + d*math.cos(a+heading), y + d*math.sin(a+heading)) for a, d in beams]


def scene_changed(reference, current):
    """Three adjacent nearer returns. Ignore scattered dropouts and isolated noise."""
    nearer = np.isfinite(current) & (np.isnan(reference) | (reference-current > .10))
    return bool(np.any(nearer & np.roll(nearer, 1) & np.roll(nearer, -1)))


def capture_allowed(raw, feedback, *, manual_charge=False):
    """Data collection only. Never alter the drive controller's ready flag."""
    if feedback.estop or feedback.fault:
        return False
    if not manual_charge:
        return feedback.ready
    return charge_conditions(raw, feedback) and feedback.stationary() and feedback.wheels_stopped is True


def charge_conditions(raw, feedback):
    return (not feedback.estop and not feedback.fault and raw.get("charging") is True and raw.get("manual_charge") is True
            and raw["current_lock"]["locked"] is False and raw["task_id"] == ""
            and raw["manualBlock"] is True and raw["blocked"] is False)


class ChargeObservation:
    """Reject motion and omit a single contradictory sample during passive capture."""

    def __init__(self):
        self.origin = None
        self.good = 0
        self.pending = None

    def accept(self, raw, sample, check):
        fb = sample.feedback
        motors = {m["motor_name"]: m for m in raw["motor_info"]}
        pos = tuple(motors[k]["position"] for k in ("LeftMotor", "RightMotor"))
        if self.origin is None:
            self.origin = pos
        if (not charge_conditions(raw, fb) or raw["is_stop"] is not True
                or any(m["stop"] is not True for m in motors.values())
                or not all(math.isfinite(x) and abs(x-y) <= .003 for x,y in zip(pos,self.origin))
                or (check.rates and max(map(abs, check.rates)) >= .005)
                or (check.unsafe and check.verdict != "unverified_spike")):
            raise RuntimeError("charge interlock or encoder motion")
        now = fb.received_at
        quiet = capture_allowed(raw, fb, manual_charge=True)
        confirmed = check.rates and max(map(abs, check.rates)) < .001
        if self.pending is not None:
            if not (quiet and confirmed and check.verdict == "normal"
                    and 0 < now-self.pending <= .15):
                raise RuntimeError("failed parked sample recheck")
            self.pending = None
        if not quiet:
            if (self.good < 5 or not confirmed or abs(fb.velocity.y) >= .005
                    or min(map(abs, sample.motor_speeds)) >= .005
                    or (max(map(abs, sample.motor_speeds)) < .005
                        and (abs(fb.velocity.x) > .005 or abs(fb.velocity.yaw) > .025))):
                raise RuntimeError("stationary state not verified")
            self.pending = now
            self.good = 0
            return False
        self.good = self.good+1 if confirmed else 0
        return True


class Monitor:
    """Baseline, first sustained echo, and independent per-layer change times."""

    def __init__(self, bounds=BOUNDS):
        self.bounds = bounds
        self.roi = inside(AXIS[None, :], AXIS[:, None], bounds)
        if not self.roi.any() or min(bounds) < -2 or max(bounds) > 2:
            raise ValueError("ROI must contain cell centres within the 4 m window")
        self.clear = deque(maxlen=10)
        self.clean = {key: deque(maxlen=3) for key in LAYERS}
        self.latest = {}
        self.before = {}
        self.first = {}
        self.echoes = []
        self.echo = self.baseline = None
        self.current = {}
        self.single = {}
        self.changes = {key: [] for key in LAYERS}
        self.stamps = {}
        self.last_map = {}
        self.frames = dict.fromkeys(LAYERS, 0)
        self.prior = {}
        self.last_echo = None
        self.echo_frames = 0

    def scan(self, t, hits):
        if self.baseline is None:
            if hits:
                self.clear.clear()
                for queue in self.clean.values():
                    queue.clear()
            else:
                self.clear.append(t)
        elif self.echo is None:
            if hits >= 3:
                if not self.echoes:
                    self.single.clear()
                    self.prior = {k: self.latest[k] > 0 for k in LAYERS}
                self.echoes.append(t)
                if len(self.echoes) == 3:
                    self.echo = self.echoes[0]
                    self.echo_frames = 2
                    for key, q in self.changes.items():
                        if len(q) >= 2 and q[0][0] >= self.echo:
                            self.first[key] = q[0][:2]
                            q.clear()
            else:
                self.echoes.clear()
                for queue in self.changes.values():
                    queue.clear()
        if self.echo is not None and hits >= 3:
            self.last_echo = t
            self.echo_frames += 1
        self._ready(t)

    def _ready(self, t):
        if self.baseline is not None or len(self.clear) < 10:
            return
        if all(len(q) == 3 and t-q[-1] < 1_000_000_000 for q in self.clean.values()):
            self.baseline = t
            self.before = self.latest.copy()

    def grid(self, key, t, stamp, grid):
        if stamp < self.stamps.get(key, 0):
            raise ValueError("map timestamp regressed")
        if stamp == self.stamps.get(key, 0):
            return
        self.stamps[key] = stamp
        self.latest[key] = grid
        self.last_map[key] = t
        if self.baseline is None:
            cells = grid[self.roi]
            if self.clear and not (cells > 0).any() and (cells == 0).mean() >= .8:
                self.clean[key].append(t)
            else:
                self.clean[key].clear()
            self._ready(t)
            return
        self.frames[key] += 1
        added = self.roi & (grid > 0) & (self.before[key] <= 0)
        count = int(added.sum())
        self.current[key] = count
        # The first map may arrive during the three-frame echo confirmation.
        start = self.echo if self.echo is not None else next(iter(self.echoes), None)
        if not count or start is None or key in self.first:
            self.changes[key].clear()
            return
        # An obstacle already present immediately before the echo is not
        # evidence of a response to that echo.
        added &= ~self.prior[key]
        if not added.any():
            self.changes[key].clear()
            return
        self.single.setdefault(key, t)
        q = self.changes[key]
        if q and (q[0][0] < start or not (q[0][2] & added).any()):
            q.clear()
        q.append((t, grid, added))
        if len(q) >= 2 and self.echo is not None:
            self.first[key] = q[0][:2]
            q.clear()

    def report(self, end):
        result = dict(bounds_xy_m=self.bounds, baseline_ns=self.baseline, echo_ns=self.echo,
                      end_ns=end, echo_frames=self.echo_frames,
                      last_echo_ns=self.last_echo, maps={})
        for key in LAYERS:
            first = self.first.get(key, (None,))[0]
            last = self.last_map.get(key)
            delay = None if first is None else (first-self.echo)/1e6
            state = ("no_baseline" if self.baseline is None else
                     "no_echo" if self.echo is None else
                     "updated" if first is not None else
                     "no_fresh_map" if last <= self.echo or end-last > 1_000_000_000 else
                     "not_observed")
            single = None if self.echo is None else self.single.get(key)
            result["maps"][key] = dict(
                pre_echo_occupied=int((self.roi & self.prior[key]).sum()) if self.echo is not None else None,
                first_seen_ns=single,
                first_seen_ms=None if single is None else (single-self.echo)/1e6,
                state=state, first_ns=first, delay_ms=delay, last_map_ns=last,
                frames_after_baseline=self.frames[key], new_occupied=self.current.get(key),
                first_new_occupied=None if first is None else int(
                    (self.roi & (self.first[key][1] > 0) & ~self.prior[key]).sum()),
                observed_after_echo_ms=None if self.echo is None else max(0, last-self.echo)/1e6)
        return result
