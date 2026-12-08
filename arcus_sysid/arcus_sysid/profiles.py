"""Excitation profiles for system identification.

A profile is a YAML file describing a sequence of segments, each with a steering and a speed signal. This module
has no ROS dependency: the commander node uses it on the car, and the offline processing scripts use it to know
exactly what was commanded.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

PACKAGE_NAME = "arcus_sysid"
DEFAULT_RATE_HZ = 100.0
SIGNAL_TYPES = ("const", "ramp", "sine", "chirp")


class ProfileError(ValueError):
    """Raised when a profile is malformed or exceeds the allowed limits."""


# --------------------------------------------------------------------------------------------------------------
# Signals
# --------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Signal:
    """One channel (steering or speed) of a segment, defined over t in [0, duration]."""

    kind: str
    params: dict[str, float]

    def value(self, t: float, duration: float) -> float:
        p = self.params
        if self.kind == "const":
            return p["value"]
        if self.kind == "ramp":
            frac = 0.0 if duration <= 0.0 else min(max(t / duration, 0.0), 1.0)
            return p["start"] + (p["end"] - p["start"]) * frac
        if self.kind == "sine":
            phase = 2.0 * math.pi * p["freq_hz"] * t + math.radians(p["phase_deg"])
            return p["offset"] + p["amplitude"] * math.sin(phase)
        if self.kind == "chirp":
            return p["offset"] + p["amplitude"] * math.sin(_chirp_phase(t, duration, p))
        raise ProfileError(f"unknown signal type '{self.kind}'")

    def bounds(self) -> tuple[float, float]:
        """Exact minimum and maximum of the signal over the segment."""
        p = self.params
        if self.kind == "const":
            return p["value"], p["value"]
        if self.kind == "ramp":
            return min(p["start"], p["end"]), max(p["start"], p["end"])
        amplitude = abs(p["amplitude"])
        return p["offset"] - amplitude, p["offset"] + amplitude

    def end_value(self, duration: float) -> float:
        return self.value(duration, duration)

    def to_dict(self) -> dict[str, Any]:
        return {"type": self.kind, **self.params}


def _chirp_phase(t: float, duration: float, p: dict[str, float]) -> float:
    f0, f1 = p["f0_hz"], p["f1_hz"]
    if duration <= 0.0:
        return 0.0
    if p["method"] == "log":
        k = f1 / f0
        return 2.0 * math.pi * f0 * duration / math.log(k) * (k ** (t / duration) - 1.0)
    return 2.0 * math.pi * (f0 * t + (f1 - f0) * t * t / (2.0 * duration))


_SIGNAL_FIELDS = {
    "const": ({"value"}, {}),
    "ramp": ({"start", "end"}, {}),
    "sine": ({"amplitude", "freq_hz"}, {"offset": 0.0, "phase_deg": 0.0}),
    "chirp": ({"amplitude", "f0_hz", "f1_hz"}, {"offset": 0.0, "method": "linear"}),
}


def _parse_signal(spec: Any, previous_end: float, variables: dict[str, float], where: str) -> Signal:
    if spec is None or spec == "hold":
        return Signal("const", {"value": previous_end})
    if not isinstance(spec, dict):
        return Signal("const", {"value": _resolve_number(spec, variables, where)})

    kind = spec.get("type")
    if kind not in SIGNAL_TYPES:
        raise ProfileError(f"{where}: signal type must be one of {SIGNAL_TYPES}, got {kind!r}")
    required, optional = _SIGNAL_FIELDS[kind]
    unknown = set(spec) - required - set(optional) - {"type"}
    if unknown:
        raise ProfileError(f"{where}: unknown fields {sorted(unknown)} for a {kind} signal")
    missing = required - set(spec)
    if missing:
        raise ProfileError(f"{where}: missing fields {sorted(missing)} for a {kind} signal")

    params: dict[str, Any] = {}
    for key in required | set(optional):
        raw = spec.get(key, optional.get(key))
        if key == "method":
            if raw not in ("linear", "log"):
                raise ProfileError(f"{where}: chirp method must be 'linear' or 'log', got {raw!r}")
            params[key] = raw
        else:
            params[key] = _resolve_number(raw, variables, f"{where}.{key}")

    if kind == "chirp":
        if params["f0_hz"] <= 0.0 or params["f1_hz"] <= 0.0:
            raise ProfileError(f"{where}: chirp frequencies must be positive")
        if params["method"] == "log" and params["f0_hz"] == params["f1_hz"]:
            raise ProfileError(f"{where}: a log chirp needs f0_hz != f1_hz")
    if kind == "sine" and params["freq_hz"] <= 0.0:
        raise ProfileError(f"{where}: sine frequency must be positive")
    return Signal(kind, params)


def _resolve_number(raw: Any, variables: dict[str, float], where: str) -> float:
    """Accept a number, "$name" or "-$name" (variables come from enclosing `for` blocks)."""
    if isinstance(raw, bool):
        raise ProfileError(f"{where}: expected a number, got {raw!r}")
    if isinstance(raw, (int, float)):
        return float(raw)
    if isinstance(raw, str):
        text = raw.strip()
        sign = 1.0
        if text.startswith("-"):
            sign, text = -1.0, text[1:].strip()
        if text.startswith("$") and text[1:] in variables:
            return sign * variables[text[1:]]
    raise ProfileError(f"{where}: expected a number, '$var' or '-$var' with a defined variable, got {raw!r}")


# --------------------------------------------------------------------------------------------------------------
# Segments and profiles
# --------------------------------------------------------------------------------------------------------------


@dataclass
class Segment:
    index: int
    name: str
    duration: float
    steering: Signal
    speed: Signal
    pause_after: bool = False
    variables: dict[str, float] = field(default_factory=dict)

    def command(self, t: float) -> tuple[float, float]:
        """(steering_rad, speed_mps) at time t from the start of the segment."""
        t = min(max(t, 0.0), self.duration)
        return self.steering.value(t, self.duration), self.speed.value(t, self.duration)

    def params(self) -> dict[str, Any]:
        """Expanded description of the segment, published in the markers and kept by the offline scripts."""
        return {
            "duration": self.duration,
            "steering": self.steering.to_dict(),
            "speed": self.speed.to_dict(),
            "pause_after": self.pause_after,
            "variables": self.variables,
        }


@dataclass
class Profile:
    name: str
    test_id: str
    description: str
    rate_hz: float
    vehicle: dict[str, float]
    limits: dict[str, float]
    segments: list[Segment]
    hash: str = ""
    source: str = ""

    @property
    def total_duration(self) -> float:
        return sum(s.duration for s in self.segments)

    def distance(self) -> float:
        """Distance driven if the car followed the speed command exactly (m), for planning the test area."""
        total = 0.0
        for seg in self.segments:
            steps = max(int(math.ceil(seg.duration * 1000.0)), 1)
            dt = seg.duration / steps
            total += sum(abs(seg.speed.value((i + 0.5) * dt, seg.duration)) * dt for i in range(steps))
        return total

    def validate(self, max_speed: float | None = None, max_steering: float | None = None) -> None:
        """Raise ProfileError if any command exceeds the profile's own limits or the given hard limits."""
        speed_limit = _tightest(self.limits.get("max_speed"), max_speed)
        steering_limit = _tightest(self.limits.get("max_steering"), max_steering)
        problems = []
        for seg in self.segments:
            is_last = seg is self.segments[-1]
            if (seg.pause_after or is_last) and abs(seg.speed.end_value(seg.duration)) > 1e-9:
                where = "the last segment" if is_last else "a pause_after segment"
                problems.append(
                    f"[{seg.index}] {seg.name}: {where} must end at speed 0 (add a ramp down), "
                    f"otherwise the car brakes abruptly when the run pauses or ends"
                )
            lo, hi = seg.speed.bounds()
            if lo < 0.0:
                problems.append(f"[{seg.index}] {seg.name}: negative speed {lo:.3f} m/s (reverse is not supported)")
            if speed_limit is not None and hi > speed_limit + 1e-9:
                problems.append(f"[{seg.index}] {seg.name}: speed {hi:.3f} m/s exceeds the limit {speed_limit:.3f}")
            lo, hi = seg.steering.bounds()
            peak = max(abs(lo), abs(hi))
            if steering_limit is not None and peak > steering_limit + 1e-9:
                problems.append(
                    f"[{seg.index}] {seg.name}: steering {peak:.3f} rad exceeds the limit {steering_limit:.3f}"
                )
        if problems:
            raise ProfileError("profile exceeds its limits:\n  " + "\n  ".join(problems))

    def sample(self, rate_hz: float | None = None) -> dict[str, list[float]]:
        """Commanded time series at a fixed rate, as the commander would publish it (offline use)."""
        rate = rate_hz or self.rate_hz
        out: dict[str, list[float]] = {"t": [], "steering": [], "speed": [], "segment_index": []}
        start = 0.0
        for seg in self.segments:
            n = max(int(round(seg.duration * rate)), 1)
            for i in range(n):
                t = i / rate
                steering, speed = seg.command(t)
                out["t"].append(start + t)
                out["steering"].append(steering)
                out["speed"].append(speed)
                out["segment_index"].append(seg.index)
            start += seg.duration
        return out


def _tightest(a: float | None, b: float | None) -> float | None:
    values = [float(v) for v in (a, b) if v is not None]
    return min(values) if values else None


class _Builder:
    """Flattens nested `repeat` / `for` blocks into a list of segments, resolving 'hold' and variables."""

    def __init__(self, vehicle: dict[str, float]):
        self.vehicle = vehicle
        self.segments: list[Segment] = []
        self.prev_steering = 0.0
        self.prev_speed = 0.0

    def add_items(self, items: Any, variables: dict[str, float], where: str) -> None:
        if not isinstance(items, list) or not items:
            raise ProfileError(f"{where}: 'segments' must be a non-empty list")
        for i, item in enumerate(items):
            here = f"{where}[{i}]"
            if not isinstance(item, dict):
                raise ProfileError(f"{here}: expected a mapping")
            if "repeat" in item:
                self._add_repeat(item, variables, here)
            elif "for" in item:
                self._add_for(item, variables, here)
            else:
                self._add_segment(item, variables, here)

    def _add_repeat(self, item: dict, variables: dict[str, float], where: str) -> None:
        _check_keys(item, {"repeat", "segments", "pause_after_each"}, where)
        count = item["repeat"]
        if not isinstance(count, int) or count < 1:
            raise ProfileError(f"{where}: 'repeat' must be a positive integer")
        for k in range(count):
            self.add_items(item.get("segments"), {**variables, "rep": float(k + 1)}, f"{where}.rep{k + 1}")
            self._pause_after_iteration(item)

    def _add_for(self, item: dict, variables: dict[str, float], where: str) -> None:
        _check_keys(item, {"for", "segments", "pause_after_each"}, where)
        loop = item["for"]
        if not isinstance(loop, dict) or set(loop) != {"name", "values"}:
            raise ProfileError(f"{where}: 'for' needs exactly 'name' and 'values'")
        name, values = loop["name"], loop["values"]
        if not isinstance(name, str) or not name.isidentifier():
            raise ProfileError(f"{where}: invalid variable name {name!r}")
        if not isinstance(values, list) or not values:
            raise ProfileError(f"{where}: 'values' must be a non-empty list")
        for v in values:
            value = _resolve_number(v, variables, f"{where}.values")
            self.add_items(item.get("segments"), {**variables, name: value}, f"{where}.{name}={value:g}")
            self._pause_after_iteration(item)

    def _pause_after_iteration(self, item: dict) -> None:
        if item.get("pause_after_each", False) and self.segments:
            self.segments[-1].pause_after = True

    def _add_segment(self, item: dict, variables: dict[str, float], where: str) -> None:
        _check_keys(item, {"name", "duration", "steering", "speed", "pause_after"}, where)
        if "duration" not in item:
            raise ProfileError(f"{where}: missing 'duration'")
        steering = _parse_signal(item.get("steering"), self.prev_steering, variables, f"{where}.steering")
        speed = _parse_signal(item.get("speed"), self.prev_speed, variables, f"{where}.speed")
        duration = self._duration(item["duration"], steering, speed, variables, where)
        name = str(item.get("name", f"segment_{len(self.segments)}"))
        for var, value in variables.items():
            name = name.replace(f"${var}", f"{value:g}")
        seg = Segment(
            index=len(self.segments),
            name=name,
            duration=duration,
            steering=steering,
            speed=speed,
            pause_after=bool(item.get("pause_after", False)),
            variables=dict(variables),
        )
        self.segments.append(seg)
        self.prev_steering = steering.end_value(duration)
        self.prev_speed = speed.end_value(duration)

    def _duration(self, spec: Any, steering: Signal, speed: Signal, variables: dict[str, float], where: str) -> float:
        if not isinstance(spec, dict):
            duration = _resolve_number(spec, variables, f"{where}.duration")
        else:
            if len(spec) != 1 or next(iter(spec)) not in ("laps", "distance", "accel"):
                raise ProfileError(f"{where}.duration: use a number or one of {{laps|distance|accel: value}}")
            key, raw = next(iter(spec.items()))
            amount = _resolve_number(raw, variables, f"{where}.duration.{key}")
            if amount <= 0.0:
                raise ProfileError(f"{where}.duration.{key} must be positive")
            duration = self._derived_duration(key, amount, steering, speed, where)
        if duration <= 0.0:
            raise ProfileError(f"{where}: duration must be positive, got {duration:g}")
        return duration

    def _derived_duration(self, key: str, amount: float, steering: Signal, speed: Signal, where: str) -> float:
        if key == "accel":
            if speed.kind != "ramp":
                raise ProfileError(f"{where}: duration {{accel}} needs a speed ramp")
            return abs(speed.params["end"] - speed.params["start"]) / amount
        if speed.kind == "const":
            mean_speed = speed.params["value"]
        elif speed.kind == "ramp":
            mean_speed = 0.5 * (speed.params["start"] + speed.params["end"])
        else:
            raise ProfileError(f"{where}: duration {{{key}}} needs a constant or ramp speed")
        if mean_speed <= 0.0:
            raise ProfileError(f"{where}: duration {{{key}}} needs a positive speed")
        if key == "distance":
            return amount / mean_speed
        # laps: circle driven with constant steering (kinematic bicycle, radius at the rear axle)
        if steering.kind != "const" or steering.params["value"] == 0.0:
            raise ProfileError(f"{where}: duration {{laps}} needs a constant, non-zero steering")
        wheelbase = self.vehicle.get("wheelbase")
        if not wheelbase:
            raise ProfileError(f"{where}: duration {{laps}} needs 'vehicle: {{wheelbase: ...}}' in the profile")
        radius = wheelbase / math.tan(abs(steering.params["value"]))
        return amount * 2.0 * math.pi * radius / mean_speed


def _check_keys(item: dict, allowed: set[str], where: str) -> None:
    unknown = set(item) - allowed
    if unknown:
        raise ProfileError(f"{where}: unknown keys {sorted(unknown)} (allowed: {sorted(allowed)})")


def parse_profile(data: Any, name: str = "profile", hash_: str = "", source: str = "") -> Profile:
    if not isinstance(data, dict):
        raise ProfileError("a profile must be a YAML mapping")
    _check_keys(data, {"test_id", "description", "rate_hz", "vehicle", "limits", "segments"}, name)
    if "test_id" not in data:
        raise ProfileError(f"{name}: missing 'test_id'")
    rate = float(data.get("rate_hz", DEFAULT_RATE_HZ))
    if not 10.0 <= rate <= 1000.0:
        raise ProfileError(f"{name}: rate_hz must be between 10 and 1000")
    vehicle = {k: float(v) for k, v in (data.get("vehicle") or {}).items()}
    limits = {k: float(v) for k, v in (data.get("limits") or {}).items()}
    _check_keys(limits, {"max_speed", "max_steering"}, f"{name}.limits")

    builder = _Builder(vehicle)
    builder.add_items(data.get("segments"), {}, f"{name}.segments")
    return Profile(
        name=name,
        test_id=str(data["test_id"]),
        description=str(data.get("description", "")),
        rate_hz=rate,
        vehicle=vehicle,
        limits=limits,
        segments=builder.segments,
        hash=hash_,
        source=source,
    )


def load_profile(path: str | Path) -> Profile:
    path = Path(path)
    raw = path.read_bytes()
    try:
        data = yaml.safe_load(raw)
    except yaml.YAMLError as exc:
        raise ProfileError(f"{path}: invalid YAML: {exc}") from exc
    return parse_profile(data, name=path.stem, hash_=hashlib.sha256(raw).hexdigest()[:12], source=str(path))


def default_profiles_dir() -> Path:
    """Installed share/arcus_sysid/profiles when available, otherwise the source tree's profiles folder."""
    try:
        from ament_index_python.packages import get_package_share_directory

        installed = Path(get_package_share_directory(PACKAGE_NAME)) / "profiles"
        if installed.is_dir():
            return installed
    except Exception:  # not in a ROS environment, or package not installed
        pass
    return Path(__file__).resolve().parent.parent / "profiles"


def resolve_profile_path(profile: str, profiles_dir: str | Path | None = None) -> Path:
    """Accept a file path, or a profile name looked up in the profiles folder (with or without .yaml)."""
    candidate = Path(profile).expanduser()
    if candidate.is_file():
        return candidate
    folder = Path(profiles_dir) if profiles_dir else default_profiles_dir()
    for path in (folder / profile, folder / f"{profile}.yaml"):
        if path.is_file():
            return path
    available = sorted(p.stem for p in folder.glob("*.yaml")) if folder.is_dir() else []
    raise ProfileError(f"profile '{profile}' not found in {folder}. Available: {', '.join(available) or 'none'}")


def segment_params_json(segment: Segment) -> str:
    return json.dumps(segment.params(), sort_keys=True)


# --------------------------------------------------------------------------------------------------------------
# Command line: inspect a profile before going on track
# --------------------------------------------------------------------------------------------------------------


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check a sysid profile and print its segments.")
    parser.add_argument("profile", nargs="?", help="profile name or path (omit to list the available profiles)")
    parser.add_argument("--profiles-dir", default=None)
    parser.add_argument("--max-speed", type=float, default=None, help="hard speed limit to check against (m/s)")
    parser.add_argument("--max-steering", type=float, default=None, help="hard steering limit to check against (rad)")
    parser.add_argument("--csv", default=None, help="write the sampled command to this CSV file")
    args = parser.parse_args(argv)

    if not args.profile:
        folder = Path(args.profiles_dir) if args.profiles_dir else default_profiles_dir()
        for path in sorted(folder.glob("*.yaml")):
            print(path.stem)
        return 0

    try:
        profile = load_profile(resolve_profile_path(args.profile, args.profiles_dir))
        profile.validate(args.max_speed, args.max_steering)
    except ProfileError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    print(f"{profile.name}  (test {profile.test_id}, hash {profile.hash}, {profile.rate_hz:g} Hz)")
    if profile.description:
        print(f"  {profile.description}")
    print(f"  {len(profile.segments)} segments, {profile.total_duration:.1f} s, about {profile.distance():.0f} m driven")
    print()
    print(f"  {'#':>3}  {'name':<28} {'dur [s]':>8}  {'steering':<34} {'speed':<28} pause")
    for seg in profile.segments:
        print(
            f"  {seg.index:>3}  {seg.name:<28} {seg.duration:>8.2f}  {_describe(seg.steering):<34} "
            f"{_describe(seg.speed):<28} {'yes' if seg.pause_after else ''}"
        )

    if args.csv:
        data = profile.sample()
        with open(args.csv, "w", encoding="utf-8") as f:
            f.write("t_s,steering_rad,speed_mps,segment_index\n")
            for row in zip(data["t"], data["steering"], data["speed"], data["segment_index"]):
                f.write(f"{row[0]:.4f},{row[1]:.6f},{row[2]:.6f},{row[3]}\n")
        print(f"\nwrote {args.csv}")
    return 0


def _describe(signal: Signal) -> str:
    p = signal.params
    if signal.kind == "const":
        return f"{p['value']:g}"
    if signal.kind == "ramp":
        return f"ramp {p['start']:g} -> {p['end']:g}"
    if signal.kind == "sine":
        return f"sine {p['offset']:g} ± {p['amplitude']:g} @ {p['freq_hz']:g} Hz"
    return f"chirp {p['offset']:g} ± {p['amplitude']:g}, {p['f0_hz']:g}->{p['f1_hz']:g} Hz {p['method']}"


if __name__ == "__main__":
    sys.exit(main())
