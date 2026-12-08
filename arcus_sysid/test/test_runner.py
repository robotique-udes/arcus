import pytest
import yaml

from arcus_sysid.profiles import parse_profile
from arcus_sysid.runner import Event, Runner, State

PROFILE = """
test_id: T99
segments:
  - {name: a, duration: 1.0, speed: 1.0, steering: 0.1}
  - {name: b, duration: 1.0, speed: {type: ramp, start: 1.0, end: 0.0}, pause_after: true}
  - {name: c, duration: 0.5, speed: 0.0, steering: -0.1}
"""


def make(on_release="retry"):
    return Runner(parse_profile(yaml.safe_load(PROFILE), name="t"), on_release=on_release)


def events(result):
    return [(e, s.name if s else None) for e, s in result.events]


def test_held_button_at_launch_must_be_released_first():
    r = make()
    assert r.step(0.0, True).events == []
    assert r.state == State.ARMED
    r.step(0.1, False)
    res = r.step(0.2, True)
    assert events(res) == [(Event.RUN_START, None), (Event.SEGMENT_START, "a")]
    assert (res.steering, res.speed) == pytest.approx((0.1, 1.0))


def test_full_run_with_pause():
    r = make()
    r.step(0.0, False)
    r.step(1.0, True)  # starts segment a at t = 1.0
    res = r.step(2.5, True)  # 1.5 s in: segment b, halfway down its ramp
    assert events(res) == [(Event.SEGMENT_END, "a"), (Event.SEGMENT_START, "b")]
    assert res.speed == pytest.approx(0.5)

    res = r.step(3.1, True)  # b ends and pauses
    assert events(res) == [(Event.SEGMENT_END, "b")]
    assert r.state == State.WAITING and (res.steering, res.speed) == (0.0, 0.0)

    assert r.step(4.0, True).events == []  # still held: a fresh press is needed
    r.step(4.1, False)
    res = r.step(4.2, True)
    assert events(res) == [(Event.SEGMENT_START, "c")]
    assert res.steering == pytest.approx(-0.1)

    res = r.step(4.8, True)
    assert events(res) == [(Event.SEGMENT_END, "c"), (Event.RUN_END, None)]
    assert r.state == State.DONE


def test_release_retries_the_segment():
    r = make("retry")
    r.step(0.0, False)
    r.step(0.0, True)
    res = r.step(0.5, False)
    assert events(res) == [(Event.SEGMENT_ABORT, "a")]
    assert r.state == State.WAITING
    res = r.step(1.0, True)  # already released, so a press restarts immediately
    assert events(res) == [(Event.SEGMENT_START, "a")]


def test_release_skips_the_segment():
    r = make("skip")
    r.step(0.0, False)
    r.step(0.0, True)
    r.step(0.5, False)
    res = r.step(1.0, True)
    assert events(res) == [(Event.SEGMENT_START, "b")]


def test_stop():
    r = make()
    assert r.stop() == []  # nothing started: no markers
    r = make()
    r.step(0.0, False)
    r.step(0.0, True)
    assert [e for e, _ in r.stop()] == [Event.SEGMENT_ABORT, Event.RUN_END]
    assert r.state == State.DONE and r.stop() == []


def test_long_tick_crosses_several_segments():
    r = make()
    r.step(0.0, False)
    r.step(0.0, True)
    res = r.step(10.0, True)  # a and b end in one tick; b pauses
    assert events(res) == [(Event.SEGMENT_END, "a"), (Event.SEGMENT_START, "b"), (Event.SEGMENT_END, "b")]
    assert r.state == State.WAITING
