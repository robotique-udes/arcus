import math
from pathlib import Path

import pytest
import yaml

from arcus_sysid.profiles import ProfileError, load_profile, main, parse_profile

PROFILES_DIR = Path(__file__).resolve().parent.parent / "profiles"


def parse(text: str):
    return parse_profile(yaml.safe_load(text), name="test")


def test_const_ramp_and_hold():
    p = parse(
        """
        test_id: T00
        segments:
          - {name: up, duration: 2.0, speed: {type: ramp, start: 0.0, end: 2.0}, steering: 0.1}
          - {name: keep, duration: 1.0}
        """
    )
    up, keep = p.segments
    assert up.command(1.0) == pytest.approx((0.1, 1.0))
    assert up.command(5.0) == pytest.approx((0.1, 2.0))  # clamped to the segment end
    assert keep.command(0.5) == pytest.approx((0.1, 2.0))  # omitted signals hold the previous value
    assert p.total_duration == pytest.approx(3.0)


def test_sine_and_chirp():
    p = parse(
        """
        test_id: T12
        segments:
          - {duration: 1.0, speed: 2.0, steering: {type: sine, amplitude: 0.1, freq_hz: 1.0}}
          - {duration: 10.0, steering: {type: chirp, amplitude: 0.1, f0_hz: 0.5, f1_hz: 4.0}}
          - {duration: 10.0, steering: {type: chirp, amplitude: 0.1, f0_hz: 0.5, f1_hz: 4.0, method: log}}
        """
    )
    sine, lin, log = p.segments
    assert sine.command(0.25)[0] == pytest.approx(0.1)
    assert sine.steering.bounds() == pytest.approx((-0.1, 0.1))
    assert sine.speed.bounds() == (2.0, 2.0)  # speed carried over from the first segment

    def cycles(seg):
        values = [seg.command(i * 1e-3)[0] for i in range(int(seg.duration * 1000) + 1)]
        return sum(1 for a, b in zip(values, values[1:]) if a < 0.0 <= b)

    # a linear chirp from 0.5 to 4 Hz over 10 s goes through (0.5 + 4) / 2 * 10 = 22.5 cycles
    assert cycles(lin) in (22, 23)
    # a log chirp goes through f0 * T * (k - 1) / ln(k) cycles, k = f1 / f0
    expected = 0.5 * 10.0 * (8.0 - 1.0) / math.log(8.0)
    assert abs(cycles(log) - expected) <= 1.0


def test_for_and_repeat_expansion():
    p = parse(
        """
        test_id: T08
        segments:
          - {name: settle, duration: 1.0, speed: 1.0, steering: 0.0}
          - for: {name: a, values: [0.05, 0.15]}
            pause_after_each: true
            segments:
              - repeat: 2
                segments:
                  - {name: "plus_$a", duration: 1.0, steering: "$a"}
                  - {name: "minus_$a", duration: 1.0, steering: "-$a"}
        """
    )
    names = [s.name for s in p.segments]
    assert names == ["settle"] + ["plus_0.05", "minus_0.05"] * 2 + ["plus_0.15", "minus_0.15"] * 2
    assert p.segments[2].command(0.0)[0] == pytest.approx(-0.05)
    assert [s.pause_after for s in p.segments] == [False, False, False, False, True, False, False, False, True]
    assert p.segments[3].variables == {"a": 0.05, "rep": 2.0}


def test_derived_durations():
    p = parse(
        """
        test_id: T06
        vehicle: {wheelbase: 0.325}
        segments:
          - {duration: {accel: 2.0}, speed: {type: ramp, start: 0.0, end: 1.0}, steering: 0.2}
          - {duration: {laps: 1.5}, speed: 1.0}
          - {duration: {distance: 4.0}, speed: 2.0, steering: 0.0}
        """
    )
    accel, laps, dist = p.segments
    assert accel.duration == pytest.approx(0.5)
    assert laps.duration == pytest.approx(1.5 * 2 * math.pi * 0.325 / math.tan(0.2))
    assert dist.duration == pytest.approx(2.0)


@pytest.mark.parametrize(
    "text, message",
    [
        ("segments: [{duration: 1}]", "test_id"),
        ("test_id: X\nsegments: [{duration: 1, speed: {type: square}}]", "signal type"),
        ("test_id: X\nsegments: [{duration: 1, steering: '$nope'}]", "defined variable"),
        ("test_id: X\nsegments: [{duration: {laps: 1}, speed: 1, steering: 0.2}]", "wheelbase"),
        ("test_id: X\nsegments: [{duration: 1, speeed: 1}]", "unknown keys"),
        ("test_id: X\nsegments: [{duration: -1}]", "positive"),
    ],
)
def test_errors(text, message):
    with pytest.raises(ProfileError, match=message):
        parse(text)


def test_validate_limits():
    p = parse(
        """
        test_id: X
        limits: {max_speed: 2.0}
        segments:
          - {duration: 1, speed: 2.5, steering: {type: sine, amplitude: 0.3, freq_hz: 1, offset: 0.1}}
        """
    )
    with pytest.raises(ProfileError, match="speed 2.500"):
        p.validate()
    with pytest.raises(ProfileError, match="steering 0.400"):
        p.validate(max_speed=10.0, max_steering=0.35)


def test_negative_speed_rejected():
    p = parse("test_id: X\nsegments: [{duration: 1, speed: -0.5}]")
    with pytest.raises(ProfileError, match="reverse"):
        p.validate()


def test_sample_matches_segments():
    p = parse(
        """
        test_id: X
        rate_hz: 50
        segments:
          - {duration: 1.0, speed: 1.0, steering: 0.0}
          - {duration: 0.5, speed: 2.0}
        """
    )
    data = p.sample()
    assert len(data["t"]) == 75
    assert data["speed"][49] == 1.0 and data["speed"][50] == 2.0
    assert data["segment_index"][-1] == 1


@pytest.mark.parametrize("path", sorted(PROFILES_DIR.glob("*.yaml")), ids=lambda p: p.stem)
def test_shipped_profiles_are_valid(path):
    profile = load_profile(path)
    profile.validate(max_speed=6.5, max_steering=0.40)
    assert profile.test_id.startswith("T")
    assert len(profile.hash) == 12
    assert profile.segments[-1].command(profile.segments[-1].duration)[1] == pytest.approx(0.0), "must end stopped"


def test_cli_lists_and_describes(capsys):
    assert main(["--profiles-dir", str(PROFILES_DIR)]) == 0
    listed = capsys.readouterr().out.split()
    assert listed
    assert main([listed[0], "--profiles-dir", str(PROFILES_DIR)]) == 0
    assert "segments" in capsys.readouterr().out
