from dataclasses import dataclass
from enum import Enum, auto

from rover_nav.lane_logic import Target


class State(Enum):
    IDLE = auto()
    DRIVING = auto()
    APPROACHING = auto()
    WAITING = auto()
    LOST = auto()


@dataclass
class Command:
    target: Target | None
    done_sign: int | None = None


class Mission:
    def __init__(
        self,
        lost_timeout: float = 1.0,
        approach_distance: float = 2.0,
        stop_offset: float = 0.5,
        stop_duration: float = 3.0,
    ) -> None:
        self.state = State.IDLE
        self.lost_after_s = lost_timeout
        self.approach_distance = approach_distance
        self.stop_offset = stop_offset
        self.stop_duration = stop_duration

        self.last_target = None
        self.last_command_time = 0.0
        self.stop_idx = None
        self.stopped_since = None

    def update(
        self,
        target: Target | None,
        now: float,
        stop: tuple[int, float] | None = None,
        speed: float = 0.0,
    ) -> Command:
        if target is not None:
            self.last_target = target
            self.last_command_time = now

        if self.state is State.WAITING:
            if self.stopped_since is None and speed < 0.05:
                self.stopped_since = now
            if (
                self.stopped_since is None
                or now - self.stopped_since < self.stop_duration
            ):
                return Command(None)

            done = self.stop_idx
            self.stop_idx = None
            self.stopped_since = None
            self.state = State.DRIVING
            return Command(target, done_sign=done)

        if stop is not None and stop[1] <= self.stop_offset:
            self.stop_idx = stop[0]
            self.state = State.WAITING
            return Command(None)

        if self.last_target is None:
            self.state = State.IDLE
            return Command(None)

        if target is None and now - self.last_command_time >= self.lost_after_s:
            self.state = State.LOST
            return Command(None)

        if stop is not None and stop[1] <= self.approach_distance:
            self.state = State.APPROACHING
        else:
            self.state = State.DRIVING
        return Command(self.last_target)
