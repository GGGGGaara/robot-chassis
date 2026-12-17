"""SRC1100 transport and feedback for the Estun mobile chassis."""
from dataclasses import dataclass
import json
import socket
import time

from .base import Feedback, Velocity
from .robokit import HEADER, STATUS_PORT
from .slam_input import finite

CONTROL_PORT = 19205
STATUS = 1100
STOP_REQUEST = 2000
SPEED_REQUEST = 2010


@dataclass(frozen=True)
class DriveSample:
    feedback: Feedback
    motor_stamps: tuple[int, int]
    motor_speeds: tuple[float, float]

    @classmethod
    def parse(cls, status, received_at):
        if type(status["ret_code"]) is not int or status["ret_code"] != 0:
            raise ValueError("SRC status rejected")
        velocity = Velocity(*(status[key] for key in ("vx", "vy", "w")))
        motors = {motor["motor_name"]: motor for motor in status["motor_info"]}
        if len(status["motor_info"]) != 2 or set(motors) != {"LeftMotor", "RightMotor"}:
            raise ValueError("expected left and right drive motor feedback")
        wheels = [motors[name] for name in ("LeftMotor", "RightMotor")]
        speeds = tuple(motor["speed"] for motor in wheels)
        if not all(map(finite, (velocity.x, velocity.y, velocity.yaw, *speeds))):
            raise ValueError("invalid SRC velocity")
        stamps = tuple(int(motor["header"]["data_nsec"]) for motor in wheels)
        if min(stamps) <= 0:
            raise ValueError("invalid motor feedback timestamp")

        available = (status["current_lock"]["locked"] is False and status["task_id"] == ""
                     and status["manualBlock"] is True and status["blocked"] is False
                     and status["charging"] is False)
        estop = any(status[key] is not False for key in ("emergency", "driver_emc", "soft_emc"))
        fault = (status["errors"] != [] or status["fatals"] != []
                 or any(motor["err"] is not False or motor["emc"] is not False for motor in wheels))
        stopped = (status["is_stop"] is True and all(motor["stop"] is True for motor in wheels)
                   and max(map(abs, speeds)) < .005)
        return cls(Feedback(received_at, velocity, available, estop, fault, stopped), stamps, speeds)


class Channel:
    """A bounded transaction on one ordered TCP stream. A failed stream is discarded."""

    def __init__(self, host, port, source, timeout=.10):
        self.host = host
        self.port = port
        self.source = (source, 0) if source else None
        self.timeout = timeout
        self.socket = None
        self.sequence = 0

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None

    def request(self, api, payload=None):
        deadline = time.monotonic() + self.timeout

        def budget():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("SRC request deadline exceeded")
            return remaining

        def receive(size):
            data = bytearray()
            while len(data) < size:
                self.socket.settimeout(budget())
                chunk = self.socket.recv(size - len(data))
                if not chunk:
                    raise ValueError("incomplete SRC response")
                data.extend(chunk)
            return data

        try:
            if self.socket is None:
                self.socket = socket.create_connection((self.host, self.port), budget(), self.source)
                self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sequence = (self.sequence + 1) % 65536
            body = b"" if payload is None else json.dumps(payload, allow_nan=False).encode()
            self.socket.settimeout(budget())
            self.socket.sendall(HEADER.pack(0x5A, 1, self.sequence, len(body), api, bytes(6)) + body)
            sync, version, sequence, length, reply, _ = HEADER.unpack(receive(HEADER.size))
            if (sync, version, sequence, reply) != (0x5A, 1, self.sequence, api + 10000) or length > 1024**2:
                raise ValueError("unexpected SRC response header")
            answer = json.loads(receive(length))
            if not isinstance(answer, dict) or type(answer.get("ret_code")) is not int or answer["ret_code"] != 0:
                raise ValueError(f"SRC request {api} rejected")
            return answer
        except (OSError, ValueError):
            self.close()
            raise


class SrcDrive:
    def __init__(self, host, source=None, *, motion=False):
        self.state = Channel(host, STATUS_PORT, source)
        self.control = Channel(host, CONTROL_PORT, source) if motion else None

    def read(self):
        return self.state.request(STATUS)

    def send(self, command):
        if self.control is None:
            raise RuntimeError("SRC motion disabled")
        if not command.finite() or command.y != 0:
            raise ValueError("invalid differential-drive command")
        self.control.request(SPEED_REQUEST, {"vx": command.x, "vy": 0., "w": command.yaw})

    def stop(self):
        if self.control is None:
            raise RuntimeError("SRC motion disabled")
        self.control.request(STOP_REQUEST)

    def close(self):
        self.state.close()
        if self.control is not None:
            self.control.close()
