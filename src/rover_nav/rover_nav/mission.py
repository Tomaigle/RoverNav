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

    def update(self, target: Target | None, now: float) -> Command:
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
