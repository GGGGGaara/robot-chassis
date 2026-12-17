"""Corroborate straight-line SRC feedback without inventing stationary samples."""
from dataclasses import dataclass

from .slam_input import finite


@dataclass(frozen=True)
class Check:
    verdict: str
    rates: tuple[float, float] | None = None

    @property
    def hold(self):
        return self.verdict == "verify_single_wheel"

    @property
    def unsafe(self):
        return self.verdict in ("overspeed", "encoder_motion", "unverified_spike",
                                "failed_recheck", "clock_regression")


class WheelCheck:
    """Only one contradictory report can enter hold. Never smooth across faults."""

    def __init__(self):
        self.previous = None
        self.streak = 0
        self.pending = None
        self.last = Check("initial")

    def update(self, raw, sample, *, straight=True):
        t = sample.feedback.received_at
        stamps = sample.motor_stamps
        motors = {m["motor_name"]: m for m in raw["motor_info"]}
        positions = tuple(motors[k].get("position") for k in ("LeftMotor", "RightMotor"))
        rates = None
        if self.previous:
            prev_t, prev_stamps, prev_positions = self.previous
            dt = tuple((a-b)*1e-9 for a,b in zip(stamps, prev_stamps))
            if min(dt) < 0:
                self.streak = 0
                self.last = Check("clock_regression")
                return self.last
            if not min(dt):
                # A duplicate cannot count as corroboration. Still reject
                # a newly reported excessive speed on the other wheel.
                if (straight and not self.last.hold and
                        max(map(abs, sample.motor_speeds)) >= .070):
                    self.streak = 0
                    self.last = Check("unverified_spike")
                return self.last
            if (0 < t-prev_t <= .2 and all(.022 <= d <= .20 for d in dt)
                    and all(map(finite, (*positions, *prev_positions)))):
                rates = tuple((a-b)/d for a,b,d in zip(positions, prev_positions, dt))
        self.previous = t, stamps, positions
        fb = sample.feedback
        speeds = sample.motor_speeds
        peaks = [abs(v) >= .070 for v in speeds]
        credible = (rates is not None and fb.ready and not fb.estop and not fb.fault
                    and abs(fb.velocity.y) < .010 and straight)
        agrees = credible and all(abs(v-r) < .022 for v,r in zip(speeds, rates))
        pending, self.pending = self.pending, None
        verdict = "normal" if rates is not None else "no_comparison"
        if straight and ((rates and max(map(abs, rates)) >= .070) or all(peaks)):
            verdict = "overspeed"
        elif fb.stationary() and rates and max(map(abs, rates)) >= .005:
            verdict = "encoder_motion"
        elif pending is not None:
            if (not agrees or any(peaks) or not 0 < t-pending <= .15
                    or abs(fb.velocity.x) >= .070 or abs(fb.velocity.yaw) >= .17):
                verdict = "failed_recheck"
            else:
                verdict = "isolated_spike"
        elif straight and any(peaks):
            if (credible and self.streak >= 5 and sum(peaks) == 1
                    and max(map(abs, rates)) <= .055
                    and abs(rates[0]-rates[1]) < .012
                    and all(abs(v-r) >= .040 if high else abs(v-r) < .022
                            for high,v,r in zip(peaks,speeds,rates))):
                self.pending = t
                verdict = "verify_single_wheel"
            else:
                verdict = "unverified_spike"
        self.streak = self.streak+1 if (verdict == "normal" and agrees
                                        and abs(fb.velocity.yaw) < .018) else 0
        self.last = Check(verdict, rates)
        return self.last

    def expired(self, now):
        return self.pending is not None and now-self.pending > .15
