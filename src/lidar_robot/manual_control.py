"""Manual operator intent with a monotonic, fail-closed deadman."""

from collections import deque
import math
from pathlib import Path

DEADMAN_S = 0.15
TICK_S = 0.025
CHALLENGE_S = 0.05
SPEEDS = ((0.025, 0.05), (0.020, 0.04), (0.08, 0.4))
KEYS = {"w": (0, 1), "s": (1, -1), "a": (2, 1), "d": (2, -1)}
SOCKET_PATH = Path.home() / ".ee403w-manual" / "control.sock"


def velocity(key, level):
    if type(key) is not str or type(level) is not int or level not in (0, 1):
        raise ValueError("invalid manual intent")
    if key == "":
        return 0.0, 0.0
    if key not in KEYS:
        raise ValueError("unknown direction")
    axis, sign = KEYS[key]
    speed = sign * SPEEDS[axis][level]
    return (0.0, speed) if axis == 2 else (speed, 0.0)


class ManualSession:
    def __init__(self):
        self.tokens = deque(maxlen=4)
        self.sequence = 0
        self.used = 0
        self.state = "disarmed"
        self.intent = (0.0, 0.0)
        self.last = None
        self.previous_axis = None
        self.last_motion = -math.inf

    def challenge(self, now):
        self.sequence += 1
        self.tokens.append((self.sequence, now))
        return self.sequence

    def expired(self, now):
        return self.last is None or now - self.last >= DEADMAN_S

    def stop(self):
        # Consume every pre-STOP challenge. A new operator gesture needs a new token.
        self.used = self.sequence
        self.state = "disarmed"
        self.intent = (0.0, 0.0)
        self.last = None

    def receive(self, message, now):
        if message == {"event": "stop"}:
            return "stop"
        if message == {"event": "idle"}:
            self.intent = (0.0, 0.0)
            self.used = self.sequence
            return None
        if not isinstance(message, dict) or message.keys() != {"token", "key", "level", "arm"}:
            raise ValueError("invalid message")
        cmd = velocity(message["key"], message["level"])
        token = message["token"]
        arm = message["arm"]
        if type(token) is not int or type(arm) is not bool or (arm and any(cmd)):
            raise ValueError("invalid authorization")
        if token <= self.used or not any(
            token == sent and 0 <= now - issued < DEADMAN_S for sent, issued in self.tokens
        ):
            return None
        self.used = token
        self.last = now
        if arm and self.state == "disarmed":
            return "prepare"
        if self.state == "enabled":
            self.intent = cmd
        return None

    def command(self, now):
        if self.state != "enabled" or self.expired(now) or not any(self.intent):
            return (0.0, 0.0)
        axis = bool(self.intent[0])
        # The velocity smoother decelerates at 1 rad/s² with a 0.4 rad/s
        # cap. Allow its 20 Hz period as well before mixing axes.
        if self.previous_axis is not None and axis != self.previous_axis and now - self.last_motion < 0.45:
            return (0.0, 0.0)
        self.previous_axis = axis
        self.last_motion = now
        return self.intent
