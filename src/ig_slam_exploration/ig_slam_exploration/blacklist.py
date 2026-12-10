"""Temporary spatial blacklist for failed exploration destinations in map coordinates."""

from dataclasses import dataclass
import math
from typing import List


@dataclass(frozen=True)
class BlacklistEntry:
    x: float
    y: float
    added_time_sec: float


class GoalBlacklist:
    """Tracks failed destinations by map-frame (x, y) with radius matching and expiration."""

    def __init__(self, radius_m: float = 0.5, expiration_sec: float = 120.0) -> None:
        if radius_m < 0.0:
            raise ValueError(f'radius_m must be non-negative, got {radius_m}')
        if expiration_sec < 0.0:
            raise ValueError(f'expiration_sec must be non-negative, got {expiration_sec}')
        self.radius_m = float(radius_m)
        self.expiration_sec = float(expiration_sec)
        self._entries: List[BlacklistEntry] = []

    def prune(self, now_sec: float) -> None:
        """Remove entries whose age meets or exceeds expiration_sec."""
        if self.expiration_sec == 0.0:
            self._entries.clear()
            return
        self._entries = [
            entry
            for entry in self._entries
            if (now_sec - entry.added_time_sec) < self.expiration_sec
        ]

    def add(self, x: float, y: float, now_sec: float) -> None:
        """Record a failed destination in the map frame."""
        self.prune(now_sec)
        self._entries.append(BlacklistEntry(float(x), float(y), float(now_sec)))

    def is_blacklisted(self, x: float, y: float, now_sec: float) -> bool:
        """Return True if (x, y) falls within radius_m of any active blacklist entry."""
        self.prune(now_sec)
        return any(
            math.hypot(x - entry.x, y - entry.y) <= self.radius_m
            for entry in self._entries
        )

    def clear(self) -> None:
        self._entries.clear()

    def __len__(self) -> int:
        return len(self._entries)
