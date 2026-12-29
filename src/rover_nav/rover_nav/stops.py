import math
from dataclasses import dataclass


@dataclass
class Sign:
    x: float
    y: float
    hits: int = 1
    done: bool = False
    last_seen: float = 0.0


class SignTracker:
    def __init__(
        self,
        min_hits: int,
        dedupe_radius: float,
        rearm_distance: float,
        max_side: float,
        max_behind: float,
    ) -> None:
        self.min_hits = min_hits
        self.dedupe_radius = dedupe_radius
        self.rearm_distance = rearm_distance
        self.max_side = max_side
        self.max_behind = max_behind

        self.signs: list[Sign] = []

    def observe(self, x: float, y: float, now: float) -> None:
        nearest = min(
            self.signs, key=lambda s: math.hypot(s.x - x, s.y - y), default=None
        )

        if (
            nearest is None
            or math.hypot(nearest.x - x, nearest.y - y) > self.dedupe_radius
        ):
            self.signs.append(Sign(x, y, last_seen=now))
            return

        if nearest.hits < self.min_hits and now - nearest.last_seen > 2.0:
            nearest.x, nearest.y, nearest.hits = x, y, 0
        nearest.last_seen = now
        nearest.x = 0.7 * nearest.x + 0.3 * x
        nearest.y = 0.7 * nearest.y + 0.3 * y
        nearest.hits += 1

    def ahead(self, rx: float, ry: float, yaw: float) -> tuple[int, float] | None:
        best = None

        for idx, sign in enumerate(self.signs):
            if sign.done:
                if math.hypot(sign.x - rx, sign.y - ry) <= self.rearm_distance:
                    continue

                sign.done = False

            if sign.hits < self.min_hits:
                continue

            dx = sign.x - rx
            dy = sign.y - ry

            along = math.cos(yaw) * dx + math.sin(yaw) * dy
            side = -math.sin(yaw) * dx + math.cos(yaw) * dy

            if along < -self.max_behind or abs(side) > self.max_side:
                continue

            if best is None or along < best[1]:
                best = (idx, along)

        return best

    def mark_done(self, idx: int) -> None:
        self.signs[idx].done = True
