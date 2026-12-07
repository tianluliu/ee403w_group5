"""Physical command session with an explicit stationary boundary."""

from collections.abc import Callable

from . import protocol
from .bridge import BridgeError
from .kinematics import DriveCommand, Twist


class MotionSession:
    def __init__(self, bridge, *, drive=None):
        self.bridge = bridge
        self._drive = drive
        self.ready = False
        self.active = False

    def inhibit(self) -> bool:
        self.active = self.ready = False
        self.bridge.stop()
        return self.bridge.disarm() and self.bridge.mcu_state == protocol.STATE_DISARMED

    def prepare(self) -> bool:
        self.ready = self.inhibit()
        return self.ready

    def update(self, command: Twist | None, *, still_fresh: Callable[[], bool] = lambda: True,
               allow_stale_zero: Callable[[], bool] = lambda: False) -> DriveCommand | None:
        """Drive fresh commands, including zero, within the prepared session."""
        if command is None:
            if self.active or self.ready or self.bridge.mcu_state == protocol.STATE_ARMED:
                self.inhibit()
            return None
        if self.active and self.bridge.mcu_state != protocol.STATE_ARMED:
            self.inhibit()
            return None
        # Idle zeros from Nav2 must neither arm the Uno nor consume preparation.
        if not self.active and (not self.ready or command == Twist()):
            return None
        try:
            if not self.active:
                self.ready = False
                self.bridge.arm()
                self.active = True
            if not still_fresh():
                if not allow_stale_zero():
                    self.inhibit()
                    return None
                command = Twist()
            drive = (self._drive or self.bridge.send_twist)(command)
            if self.bridge.mcu_state != protocol.STATE_ARMED:
                self.inhibit()
                return None
            return drive
        except (BridgeError, ValueError):
            self.inhibit()
            raise
