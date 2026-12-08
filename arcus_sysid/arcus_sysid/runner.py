"""Run state machine for a sysid profile, independent of ROS so it can be unit tested.

States:
    ARMED    waiting for the first dead-man press (a press already held at launch must be released first)
    RUNNING  playing a segment
    WAITING  paused after a `pause_after` segment or a dead-man release; a fresh press (release, then press)
             starts the next segment (or retries the aborted one)
    DONE     finished or stopped; commands zero
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from .profiles import Profile, Segment


class State(Enum):
    ARMED = "armed"
    RUNNING = "running"
    WAITING = "waiting"
    DONE = "done"


class Event(Enum):
    RUN_START = 0
    SEGMENT_START = 1
    SEGMENT_END = 2
    SEGMENT_ABORT = 3
    RUN_END = 4


@dataclass
class StepResult:
    steering: float
    speed: float
    events: list[tuple[Event, Segment | None]] = field(default_factory=list)


class Runner:
    def __init__(self, profile: Profile, on_release: str = "retry"):
        if on_release not in ("retry", "skip"):
            raise ValueError("on_release must be 'retry' or 'skip'")
        self.profile = profile
        self.on_release = on_release
        self.state = State.ARMED
        self.index = 0
        self._segment_start = 0.0
        self._released = False

    @property
    def segment(self) -> Segment | None:
        return self.profile.segments[self.index] if self.index < len(self.profile.segments) else None

    def step(self, now: float, deadman_ok: bool) -> StepResult:
        result = StepResult(0.0, 0.0)

        if self.state in (State.ARMED, State.WAITING):
            if not deadman_ok:
                self._released = True
                return result
            if not self._released:
                return result
            if self.state == State.ARMED:
                result.events.append((Event.RUN_START, None))
            self._start_segment(now, result)

        if self.state != State.RUNNING:
            return result

        if not deadman_ok:
            result.events.append((Event.SEGMENT_ABORT, self.segment))
            if self.on_release == "skip":
                self.index += 1
            self._pause_or_finish(result, released=True)
            return result

        segment = self.segment
        t = now - self._segment_start
        while t >= segment.duration:
            result.events.append((Event.SEGMENT_END, segment))
            self.index += 1
            if segment.pause_after or self.segment is None:
                self._pause_or_finish(result, released=False)
                return result
            self._segment_start += segment.duration
            t -= segment.duration
            segment = self.segment
            result.events.append((Event.SEGMENT_START, segment))

        result.steering, result.speed = segment.command(t)
        return result

    def stop(self) -> list[tuple[Event, Segment | None]]:
        """Stop the run now (service call or shutdown). Returns the events to publish."""
        events: list[tuple[Event, Segment | None]] = []
        if self.state == State.DONE:
            return events
        if self.state == State.RUNNING:
            events.append((Event.SEGMENT_ABORT, self.segment))
        if self.state != State.ARMED:
            events.append((Event.RUN_END, None))
        self.state = State.DONE
        return events

    def _start_segment(self, now: float, result: StepResult) -> None:
        self.state = State.RUNNING
        self._segment_start = now
        result.events.append((Event.SEGMENT_START, self.segment))

    def _pause_or_finish(self, result: StepResult, released: bool) -> None:
        if self.segment is None:
            self.state = State.DONE
            result.events.append((Event.RUN_END, None))
        else:
            self.state = State.WAITING
            self._released = released
