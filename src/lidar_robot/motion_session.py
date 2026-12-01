"""Physical command session with an explicit stationary boundary."""

from collections.abc import Callable

from . import protocol
from .bridge import BridgeError
from .kinematics import Twist


class MotionSession:
    def __init__(self, bridge):
        self.bridge = bridge
        self.ready = False
        self.active = False

    def inhibit(self) -> bool:
        self.active = self.ready = False
        self.bridge.stop()
        return self.bridge.disarm() and self.bridge.mcu_state == protocol.STATE_DISARMED

    def prepare(self) -> bool:
        self.ready = self.inhibit()
        return self.ready

    def update(self, command: Twist | None, *, still_fresh: Callable[[], bool] = lambda: True) -> None:
        """None is stale/invalid. An explicit fresh zero opens the next session."""
        if command is None:
            if self.active or self.bridge.mcu_state == protocol.STATE_ARMED:
                self.inhibit()
            return
        if command == Twist():
            if self.active or not self.ready or self.bridge.mcu_state == protocol.STATE_ARMED:
                self.prepare()
            return
        if self.active and self.bridge.mcu_state != protocol.STATE_ARMED:
            self.inhibit()
            return
        if not (self.ready or self.active):
            return
        try:
            if not self.active:
                self.ready = False
                self.bridge.arm()
                self.active = True
            if not still_fresh():
                self.inhibit()
                return
            self.bridge.send_twist(command)
            if self.bridge.mcu_state != protocol.STATE_ARMED:
                self.inhibit()
        except (BridgeError, ValueError):
            self.inhibit()
            raise
