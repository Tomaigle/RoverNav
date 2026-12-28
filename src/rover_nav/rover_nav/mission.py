from dataclasses import dataclass
from enum import Enum, auto

from rover_nav.lane_logic import Target


class State(Enum):
    IDLE = auto()
    WAITING = auto()
    DRIVING = auto()
    LOST = auto()


@dataclass
class Command:
    target: Target | None


class Mission:
    def __init__(self, lost_timeout: float = 1.0) -> None:
        self.state = State.IDLE
        self.lost_after_s = lost_timeout
        self.last_command_time = 0.0
        self.last_target = None

        self.stop_until = None
        self.active_sign_idx = None
        self.stop_duration = 5.0

    def trigger_stop(self, sign_idx: int, now: float) -> None:
        if self.active_sign_idx == sign_idx and self.stop_until is not None:
            return
        self.active_sign_idx = sign_idx
        self.stop_until = now + self.stop_duration
        self.state = State.WAITING

    def update(self, target: Target | None, now: float) -> Command:
        if self.stop_until is not None:
            if now < self.stop_until:
                self.state = State.WAITING
                return Command(None)
            self.stop_until = None

        if target is not None:
            self.last_target = target
            self.last_command_time = now
            self.state = State.DRIVING
            return Command(target)

        if self.last_target is None:
            self.state = State.IDLE
            return Command(None)

        if now - self.last_command_time >= self.lost_after_s:
            self.state = State.LOST
            return Command(None)

        return Command(self.last_target)
