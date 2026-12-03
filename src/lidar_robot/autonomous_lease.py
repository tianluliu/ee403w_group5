"""Steady-time authorization for one prepared autonomous goal."""

from uuid import uuid4


class AutonomousLease:
    TIMEOUT_MS = 2000

    def __init__(self):
        self.clear()

    def start(self, now_ms: int) -> str:
        self.token = uuid4().hex
        self.last_seen_ms = now_ms
        self.confirmed = False
        return self.token

    def clear(self) -> None:
        self.token = None
        self.last_seen_ms = None
        self.confirmed = False

    def age_ms(self, now_ms: int) -> int | None:
        return None if self.last_seen_ms is None else now_ms - self.last_seen_ms

    def expired(self, now_ms: int) -> bool:
        age = self.age_ms(now_ms)
        return age is not None and age >= self.TIMEOUT_MS

    def valid(self, now_ms: int) -> bool:
        return self.confirmed and not self.expired(now_ms)

    def renew(self, token: str, now_ms: int) -> None:
        if self.token is not None and token == self.token and not self.expired(now_ms):
            self.last_seen_ms = now_ms
            self.confirmed = True
