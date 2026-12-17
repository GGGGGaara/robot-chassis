"""Supervised WASD control through the direct SRC adapter."""
import argparse
import ctypes
from dataclasses import dataclass
import ipaddress
import math
import threading
import time

from .base import BaseController, Velocity
from .slam_input import scans_from_status
from .src_drive import DriveSample, SrcDrive
from .wheel_check import WheelCheck


COMMANDS = {
    "w": Velocity(x=.035),
    "s": Velocity(x=-.035),
    "a": Velocity(yaw=.10),
    "d": Velocity(yaw=-.10),
}
INPUT_TIMEOUT = .18
SENSOR_TIMEOUT = .25
REFRESH_MS = 20
POLL_INTERVAL = .04
IO_ERRORS = (OSError, ValueError, TypeError, KeyError, OverflowError, RuntimeError)


@dataclass(frozen=True)
class Intent:
    enabled: bool = False
    key: str = ""
    updated: float = 0.


def stop_zone_hit(points, command):
    """Block the direction of travel and protect the full sweep during turns."""
    for x, y in points:
        if command.yaw:
            if math.hypot(x, y) <= .60:
                return True
        elif command.x > 0 and .405 <= x <= .60 and abs(y) <= .39:
            return True
        elif command.x < 0 and -.60 <= x <= -.405 and abs(y) <= .39:
            return True
    return False


class Teleop:
    def __init__(self, transport, *, execute):
        self.transport = transport
        self.execute = execute
        self.base = BaseController(linear_limit=.035, lateral_limit=0., angular_limit=.10)
        self.motor_stamps = None
        self.laser_stamps = {}
        self.points = {}
        self.safety_status = None
        self.status_received = None
        self.stop_pending = False
        self.motion_possible = False
        self.applied_key = None
        self.message = "正在读取底盘"
        self.wheels = None
        self.check = WheelCheck()
        self.last_stop = None

    def observe(self, raw, now):
        sample = DriveSample.parse(raw, now)
        scans = scans_from_status(raw)
        for name, (x, y, _, heading, beams, stamp) in scans.items():
            if len(beams) < 8:
                raise ValueError("not enough beams in a scan")
            previous = self.laser_stamps.get(name)
            if previous is not None and stamp < previous[0]:
                raise ValueError("laser timestamp regressed")
            if previous is None or stamp > previous[0]:
                self.laser_stamps[name] = stamp, now
                self.points[name] = [(x+d*math.cos(a+heading), y+d*math.sin(a+heading))
                                     for a, d in beams]
        check = self.check.update(raw, sample, straight=not self.base.command.yaw)
        if (check.unsafe or check.hold or not sample.feedback.stationary()
                or not sample.feedback.ready or sample.feedback.estop or sample.feedback.fault):
            self.base.invalidate_stillness()
        if self.motor_stamps is None or all(new > old for new, old in
                                            zip(sample.motor_stamps, self.motor_stamps)):
            self.motor_stamps = sample.motor_stamps
            self.wheels = sample.motor_speeds
            if not check.unsafe and not check.hold:
                self.base.update_feedback(sample.feedback, now)
        self.safety_status = sample.feedback
        self.status_received = now

    def ingest(self, raw, received):
        try:
            self.observe(raw, received)
        except IO_ERRORS:
            self.base.invalidate_stillness()
            self.status_received = None

    def stop(self, now, reason):
        self.last_stop = self.message = reason
        self.base.stop(now)
        self.stop_pending = True
        try:
            self.transport.stop()
        except IO_ERRORS:
            self.message = "停车未应答，请按实体急停"
            return
        self.stop_pending = False
        self.motion_possible = False
        self.applied_key = None

    def feedback_problem(self, now):
        fb = self.safety_status
        if self.status_received is None or now - self.status_received >= SENSOR_TIMEOUT:
            return "底盘状态缺失或超时"
        if fb.estop:
            return "底盘急停"
        if fb.fault:
            return "底盘或电机故障"
        if not fb.ready:
            return "底盘未就绪"
        if not self.base.fresh(now):
            return "双轮反馈未更新"
        if not self.base.healthy(now):
            return "等待有效电机状态"
        for name, label in (("laser", "前"), ("laser1", "后")):
            if name not in self.laser_stamps or now-self.laser_stamps[name][1] >= SENSOR_TIMEOUT:
                return label+"雷达未更新"
        return None

    def tick(self, intent, now):
        if self.stop_pending:
            self.stop(now, "正在确认停车")
        feedback = self.safety_status
        problem = self.feedback_problem(now)
        healthy = problem is None
        live_input = now - intent.updated < INPUT_TIMEOUT
        wants_motion = live_input and intent.enabled and intent.key in COMMANDS
        if not self.execute:
            self.message = "只读预检：" + (problem or "底盘、双雷达与轮速在线")
            return

        if self.stop_pending:
            return
        if feedback is not None and (feedback.estop or feedback.fault):
            reason = "底盘急停" if feedback.estop else "底盘或电机故障"
            if self.motion_possible or self.base.enabled:
                self.stop(now, reason)
            else:
                self.message = reason
            return
        if self.check.last.unsafe or self.check.expired(now):
            reason = {
                "overspeed": "双轮或编码器速度超限",
                "encoder_motion": "静止标志与编码器位移不符",
                "clock_regression": "电机时间戳回退",
                "failed_recheck": "单轮尖峰复核失败",
                "unverified_spike": "轮速超限，缺少一致的位置反馈",
            }.get(self.check.last.verdict, "单轮尖峰复核超时")
            if self.motion_possible or self.base.enabled:
                self.stop(now, reason)
            else:
                self.message = reason
            return
        if not healthy or not wants_motion:
            if self.motion_possible or self.base.enabled:
                reason = (problem if not healthy else
                          "按键输入超时" if not live_input else "已松键或退出控制")
                self.stop(now, reason)
            elif not healthy:
                self.message = problem
            elif intent.enabled and not intent.key and self.base.stop_after is None:
                if feedback.stationary():
                    self.stop(now, "正在确认初始停车")
                else:
                    self.message = "检测到底盘仍在移动"
            elif intent.enabled and self.base.stop_confirmed(now):
                self.message = "控制已就绪，按住 WASD 移动"
            elif self.base.stop_after is not None and not self.base.stop_confirmed(now):
                self.message = "等待双轮停车确认"
            else:
                self.message = "双轮已停稳" if self.base.stop_confirmed(now) else "等待操作者启用"
            return

        if self.motion_possible and self.applied_key != intent.key:
            self.stop(now, "换向前停车")
            return
        command = COMMANDS[intent.key]
        measured = self.safety_status.velocity
        # Small yaw noise during straight travel stays within the straight
        # stop zone's lateral margin over the feedback timeout.
        measured_sweep = (Velocity(x=measured.x)
                          if abs(measured.x) >= .008 and abs(measured.yaw) < .018 else measured)
        points = [point for scan in self.points.values() for point in scan]
        if self.check.last.hold and not self.base.enabled:
            self.message = "正在复核单轮尖峰"
            return
        if self.check.last.hold and self.base.enabled:
            # Never continue the previous nonzero command on ambiguous feedback.
            if stop_zone_hit(points, command) or stop_zone_hit(points, measured_sweep):
                self.stop(now, "近距保护触发，等待通道恢复")
            elif not self.base.set_command(Velocity(), now):
                self.stop(now, "指令超时，已请求停车")
            else:
                try:
                    self.transport.send(Velocity())
                    self.message = "零速等待下一帧轮速复核"
                except IO_ERRORS:
                    self.stop(now, "零速未应答，已请求停车")
            return
        if abs(measured.x) >= .07 or abs(measured.y) >= .015 or abs(measured.yaw) >= .17:
            if self.motion_possible or self.base.enabled:
                self.stop(now, "车体速度超限")
            else:
                self.message = "车体速度超限"
            return
        if (stop_zone_hit(points, command)
                or (not measured.stationary() and stop_zone_hit(points, measured_sweep))):
            if self.motion_possible or self.base.enabled:
                self.stop(now, "近距保护触发，等待通道恢复")
            else:
                self.message = "近距保护触发，等待通道恢复"
            return
        if not self.base.enabled:
            if self.base.stop_after is None:
                if self.safety_status.stationary():
                    self.stop(now, "正在确认初始停车")
                else:
                    self.message = "检测到底盘仍在移动"
                return
            if (not self.safety_status.stationary() or not self.base.stop_confirmed(now)
                    or not self.base.enable(now)):
                self.message = "等待双轮停车确认"
                return
        if not self.base.set_command(command, now):
            self.stop(now, "指令超时，已请求停车")
            return
        self.motion_possible = True
        try:
            self.transport.send(self.base.output(now))
        except IO_ERRORS:
            self.stop(now, "速度未应答，已请求停车")
            return
        self.applied_key = intent.key
        self.message = f"正在执行 {intent.key.upper()}"

    @property
    def stopped(self):
        return self.base.stop_confirmed(time.monotonic()) and not self.stop_pending


class ControlWindow:
    def __init__(self, root, controller):
        import tkinter as tk
        from tkinter import ttk

        self.root = root
        self.controller = controller
        self.intent = Intent()
        self.held = set()
        self.enabled = False
        self.closing = threading.Event()
        self.wake = threading.Event()
        self.reading_done = threading.Event()
        self.snapshot = None
        self.last_snapshot = None
        self.status = ("正在连接", None)
        self.message = tk.StringVar(value="正在连接")
        self.wheels = tk.StringVar(value="轮速等待中")

        root.title("埃斯顿底盘遥控器")
        root.minsize(430, 245)
        panel = ttk.Frame(root, padding=20)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="W 前进    S 后退    A 左转    D 右转",
                  font=("Microsoft YaHei UI", 14)).pack(anchor="w")
        ttk.Label(panel, text="按住移动，松开停车。空格或 Esc 停车并退出控制。").pack(anchor="w", pady=(8, 0))
        ttk.Label(panel, textvariable=self.message, wraplength=400).pack(anchor="w", pady=(14, 2))
        ttk.Label(panel, textvariable=self.wheels).pack(anchor="w")
        actions = ttk.Frame(panel)
        actions.pack(anchor="w", pady=(14, 0))
        self.enable_button = ttk.Button(actions, text="启用键盘控制", command=self.enable)
        self.enable_button.pack(side="left")
        if not controller.execute:
            self.enable_button.state(["disabled"])
        ttk.Button(actions, text="停车", command=self.disable).pack(side="left", padx=10)
        root.bind("<KeyPress>", self.key_down)
        root.bind("<KeyRelease>", self.key_up)
        root.bind("<FocusOut>", self.focus_out)
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.reader = threading.Thread(target=self.read_feedback, name="SRC feedback")
        self.worker = threading.Thread(target=self.control_loop, name="SRC control")
        self.reader.start()
        self.worker.start()
        root.after(REFRESH_MS, self.refresh)

    def enable(self):
        if not self.closing.is_set():
            self.held.clear()
            self.enabled = True
            self.enable_button.state(["disabled"])
            self.root.focus_set()
            self.publish_intent()

    @staticmethod
    def physically_held():
        if hasattr(ctypes, "windll"):
            return {key for key in COMMANDS if ctypes.windll.user32.GetAsyncKeyState(ord(key.upper())) & 0x8000}
        return None

    def disable(self):
        self.held.clear()
        self.enabled = False
        if self.controller.execute and not self.closing.is_set():
            self.enable_button.state(["!disabled"])
        self.publish_intent()

    def publish_intent(self):
        key = next(iter(self.held)) if len(self.held) == 1 else ""
        previous = self.intent
        self.intent = Intent(self.enabled, key, time.monotonic())
        if previous.enabled != self.enabled or previous.key != key:
            self.wake.set()

    def key_down(self, event):
        key = event.keysym.lower()
        if key in ("space", "escape"):
            self.disable()
            return "break"
        if key in COMMANDS:
            if self.enabled:
                self.held.add(key)
                self.publish_intent()
            return "break"

    def key_up(self, event):
        if event.keysym.lower() in COMMANDS:
            key = event.keysym.lower()
            pressed = self.physically_held()
            if pressed is None or key not in pressed:
                self.held.discard(key)
                self.publish_intent()
            return "break"

    def focus_out(self, _):
        self.root.after_idle(self.check_focus)

    def check_focus(self):
        if self.enabled and self.root.focus_displayof() is None:
            self.disable()

    def refresh(self):
        self.check_focus()
        pressed = self.physically_held()
        if pressed is not None and self.enabled:
            self.held = pressed
        self.publish_intent()
        message, wheels = self.status
        self.message.set(message)
        self.wheels.set("轮速暂无" if wheels is None else
                        f"左轮 {wheels[0]:+.3f}    右轮 {wheels[1]:+.3f} m/s")
        if not self.closing.is_set() or self.worker.is_alive():
            self.root.after(REFRESH_MS, self.refresh)
        else:
            self.root.destroy()

    def close(self):
        self.closing.set()
        self.wake.set()
        self.disable()
        self.enable_button.state(["disabled"])

    def read_feedback(self):
        while not self.reading_done.is_set():
            started = time.monotonic()
            try:
                raw = self.controller.transport.read()
            except OSError:
                # A single missed poll does not extend the last valid sample.
                pass
            except IO_ERRORS:
                self.snapshot = time.monotonic(), None
            else:
                self.snapshot = time.monotonic(), raw
            self.reading_done.wait(max(.004, POLL_INTERVAL - (time.monotonic() - started)))

    def update_control(self, intent):
        snapshot = self.snapshot
        if snapshot is not None and snapshot is not self.last_snapshot:
            self.last_snapshot = snapshot
            self.controller.ingest(snapshot[1], snapshot[0])
        now = time.monotonic()
        self.controller.tick(intent, now)
        wheels = self.controller.wheels if self.controller.base.fresh(now) else None
        message = self.controller.message
        if self.controller.last_stop and message != self.controller.last_stop:
            message += "  |  上次停车 " + self.controller.last_stop
        self.status = message, wheels

    def control_loop(self):
        try:
            while not self.closing.is_set():
                self.wake.clear()
                self.update_control(self.intent)
                self.wake.wait(POLL_INTERVAL)
        finally:
            if self.controller.execute and (self.controller.motion_possible
                                            or self.controller.stop_pending
                                            or self.controller.base.stop_after is not None):
                self.finish_stop()
            self.reading_done.set()
            self.reader.join()
            self.controller.transport.close()

    def finish_stop(self):
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            self.update_control(Intent(updated=time.monotonic()))
            if self.controller.stopped:
                return
            time.sleep(.04)
        self.status = "停车反馈未确认，请按实体急停", self.controller.wheels
        time.sleep(2.)


def main():
    import tkinter as tk

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, type=ipaddress.IPv4Address)
    parser.add_argument("--bind", type=ipaddress.IPv4Address)
    parser.add_argument("--execute", action="store_true", help="allow keyboard motion after enabling")
    args = parser.parse_args()

    root = tk.Tk()
    source = SrcDrive(str(args.host), str(args.bind) if args.bind else None, motion=args.execute)
    ControlWindow(root, Teleop(source, execute=args.execute))
    root.mainloop()


if __name__ == "__main__":
    main()
