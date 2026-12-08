"""Manual operator intent with a monotonic, fail-closed deadman."""

from collections import deque
import math
from pathlib import Path

DEADMAN_S = 0.15
LINK_DEADMAN_S = 0.35
TICK_S = 0.025
GUI_PROOF_S = DEADMAN_S
KEYS = {"w": (0.05, 0.0), "s": (-0.04, 0.0), "a": (0.0, 0.4), "d": (0.0, -0.4)}
STOP_REASONS = {
    "stop": "Operator STOP",
    "focus_loss": "GUI focus lost",
    "operator_disconnect": "Operator disconnected",
    "gui_closed": "GUI closed",
    "gui_deadline": "Mac GUI event-loop deadline missed",
    "ssh_deadline": "Mac did not receive an SSH challenge before deadline",
}
SOCKET_PATH = Path.home() / ".ee403w-manual" / "control.sock"


def velocity(key):
    if type(key) is not str or (key and key not in KEYS):
        raise ValueError("invalid manual direction")
    return KEYS.get(key, (0.0, 0.0))


class ManualSession:
    def __init__(self, speed=None):
        self.directions = KEYS if speed is None else {
            "w": (speed.forward, 0.0), "s": (-speed.reverse, 0.0),
            "a": (0.0, speed.angular), "d": (0.0, -speed.angular),
        }
        self.neutral_s = 0.45 if speed is None else max(
            0.45, speed.angular + 0.05, speed.forward / 0.3 + 0.05, speed.reverse / 0.3 + 0.05)
        self.tokens = deque(maxlen=16)
        self.sequence = 0
        self.used = 0
        self.state = "disarmed"
        self.intent = (0.0, 0.0)
        self.last = None
        self.deadline = self.intent_until = self.resume_after = -math.inf
        self.rejection = ""
        self.challenge_age_ms = None
        self.previous_axis = None
        self.last_motion = -math.inf

    def challenge(self, now):
        self.sequence += 1
        self.tokens.append((self.sequence, now))
        return self.sequence

    def expired(self, now):
        return now >= self.deadline

    def stop(self):
        # Consume every pre-STOP challenge. A new operator gesture needs a new token.
        self.used = self.sequence
        self.state = "disarmed"
        self.intent = (0.0, 0.0)
        self.last = None
        self.deadline = self.intent_until = self.resume_after = -math.inf

    def _hold_if_stale(self, now):
        if any(self.intent) and now >= self.intent_until:
            self.resume_after = max(self.resume_after, self.intent_until)
            self.intent = (0.0, 0.0)

    def receive(self, message, now):
        if not isinstance(message, dict):
            raise ValueError("manual frame must be an object")
        if message.keys() == {"event"} and type(message["event"]) is str:
            event = message["event"]
            if event in STOP_REASONS:
                return event
        if message.keys() == {"event", "token"} and message["event"] == "idle":
            token = message["token"]
            if type(token) is not int or not 0 <= token <= self.sequence:
                raise ValueError("invalid idle sequence")
            if token >= self.used:
                self.used = token
                self.intent = (0.0, 0.0)
                self.intent_until = -math.inf
            return None
        if message.keys() != {"token", "key", "arm", "gui_age_ms"}:
            raise ValueError("unexpected manual message fields")
        key = message["key"]
        velocity(key)  # Validate type and direction before looking up the selected cap.
        cmd = self.directions.get(key, (0.0, 0.0))
        token, arm, gui_age = message["token"], message["arm"], message["gui_age_ms"]
        if (type(token) is not int or token <= 0 or type(arm) is not bool
                or type(gui_age) is not int or not 0 <= gui_age < GUI_PROOF_S * 1000
                or (arm and any(cmd))):
            raise ValueError("invalid manual token, authorization or GUI age")
        if token <= self.used:
            return None  # A replay cannot change current intent, freshness or diagnostics.
        issued = next((stamp for seq, stamp in self.tokens if seq == token), None)
        if issued is None:
            self.rejection = "unknown challenge" if token > self.sequence else "challenge aged out"
            return None
        self.challenge_age_ms = round((now - issued) * 1000, 1)
        # A bounded round trip proves the live link. Use the issue time
        # so buffered replies cannot renew the session beyond their age.
        if now >= issued + LINK_DEADMAN_S:
            self.rejection = f"expired link challenge ({self.challenge_age_ms} ms round trip)"
            return None
        self._hold_if_stale(now)
        self.rejection = ""
        self.used = token
        self.last = now
        self.deadline = issued + LINK_DEADMAN_S

        # Earliest possible GUI sample, without synchronizing clocks.
        # Preserve the original 150 ms bound for any nonzero command.
        proof = issued - gui_age / 1000
        self.intent_until = proof + DEADMAN_S
        fresh = now < self.intent_until and proof >= self.resume_after
        if arm and self.state == "disarmed" and fresh:
            return "prepare"
        if self.state == "enabled":
            if fresh:
                self.intent = cmd
                self.resume_after = -math.inf
            else:
                if now >= self.intent_until and (any(cmd) or any(self.intent)):
                    self.resume_after = max(self.resume_after, self.intent_until)
                self.intent = (0.0, 0.0)
        return None

    def command(self, now):
        self._hold_if_stale(now)
        if self.state != "enabled" or self.expired(now) or now >= self.intent_until or not any(self.intent):
            return (0.0, 0.0)
        axis = bool(self.intent[0])
        # The velocity smoother decelerates at 1 rad/s² with a 0.4 rad/s
        # cap. Allow its 20 Hz period as well before mixing axes.
        if self.previous_axis is not None and axis != self.previous_axis and now - self.last_motion < self.neutral_s:
            return (0.0, 0.0)
        self.previous_axis = axis
        self.last_motion = now
        return self.intent
