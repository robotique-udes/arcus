"""Automatic rosbag recording for system identification runs.

Runs `ros2 bag record` as a child process, names the bag following the test plan
(`YYYYMMDD_<surface>_<testID>_<variant>_<run#>`) and writes a `sysid_run.yaml` next to the bag data so every
recording says what produced it. No rclpy dependency: the commander node and the standalone `sysid_record`
command both use it.
"""

from __future__ import annotations

import argparse
import os
import re
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Sequence

import yaml

DEFAULT_TOPICS = [
    "/drive",
    "/sysid/drive",
    "/sysid/marker",
    "/deadman_active",
    "/node_error_code",
    "/master_error_code",
    "/sensors/core",
    "/sensors/servo_position_command",
    "/imu/raw",
    "/scan",
    "/pf/pose/odom",
    "/odometry/filtered",
    "/odom",
    "/tf",
    "/tf_static",
]

DEFAULT_REQUIRED_TOPICS = ["/drive", "/deadman_active", "/tf"]

METADATA_FILE = "sysid_run.yaml"
PROFILE_COPY_FILE = "profile.yaml"
DEFAULT_RECORD_DIR = "~/sysid_bags"


class RecorderError(RuntimeError):
    """The recorder could not start or stopped unexpectedly."""


def sanitize(label: str, lower: bool = True) -> str:
    """Make a label safe for the bag name: '-' instead of spaces and underscores, lowercase by default."""
    text = re.sub(r"[\s_]+", "-", label.strip())
    text = text.lower() if lower else text
    text = re.sub(r"[^A-Za-z0-9.+\-]", "", text)
    return text.strip("-") or "unknown"


def next_bag_path(
    record_dir: str | Path, test_id: str, surface: str, variant: str, date: datetime | None = None
) -> Path:
    """First free path `<dir>/YYYYMMDD_<surface>_<testID>_<variant>_<NN>`, numbering from 01."""
    folder = Path(record_dir).expanduser()
    day = (date or datetime.now()).strftime("%Y%m%d")
    prefix = f"{day}_{sanitize(surface)}_{sanitize(test_id, lower=False)}_{sanitize(variant)}"
    used = []
    if folder.is_dir():
        pattern = re.compile(re.escape(prefix) + r"_(\d+)$")
        for entry in folder.iterdir():
            match = pattern.match(entry.name)
            if match:
                used.append(int(match.group(1)))
    return folder / f"{prefix}_{(max(used) + 1) if used else 1:02d}"


def git_commit(repo: str | Path) -> str:
    """Commit hash of the repository, with '-dirty' if it has uncommitted changes; 'unknown' on failure."""
    repo = Path(repo).expanduser()
    try:
        commit = subprocess.run(
            ["git", "-C", str(repo), "rev-parse", "--short=12", "HEAD"],
            capture_output=True, text=True, timeout=5, check=True,
        ).stdout.strip()
        dirty = subprocess.run(
            ["git", "-C", str(repo), "status", "--porcelain", "--untracked-files=no"],
            capture_output=True, text=True, timeout=5, check=True,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"
    return f"{commit}-dirty" if dirty else commit


def write_metadata(bag_path: str | Path, data: dict[str, Any]) -> Path:
    """Write (or overwrite) sysid_run.yaml in the bag folder."""
    path = Path(bag_path) / METADATA_FILE
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    return path


class BagRecorder:
    """`ros2 bag record` in a child process.

    The child runs in its own session so a Ctrl-C in the terminal reaches only the parent, which then stops
    the recorder itself after the last markers are written.
    """

    def __init__(self, command: Sequence[str] = ("ros2", "bag", "record")):
        self._command = list(command)
        self._process: subprocess.Popen | None = None
        self.path: Path | None = None
        self.log_path: Path | None = None
        self._log_file = None

    def start(self, path: str | Path, topics: Sequence[str], storage: str = "") -> None:
        path = Path(path).expanduser()
        if path.exists():
            raise RecorderError(f"{path} already exists")
        path.parent.mkdir(parents=True, exist_ok=True)
        args = [*self._command, "-o", str(path)]
        if storage:
            args += ["-s", storage]
        args += list(topics)

        # ros2 bag refuses an existing output folder, so its log goes next to it until the bag is closed.
        self.log_path = path.parent / f".{path.name}.recorder.log"
        self._log_file = open(self.log_path, "w", encoding="utf-8")
        try:
            self._process = subprocess.Popen(
                args, stdout=self._log_file, stderr=subprocess.STDOUT, start_new_session=True
            )
        except OSError as exc:
            self._log_file.close()
            raise RecorderError(f"cannot run {' '.join(self._command)}: {exc}") from exc
        self.path = path

    def alive(self) -> bool:
        return self._process is not None and self._process.poll() is None

    def returncode(self) -> int | None:
        return None if self._process is None else self._process.poll()

    def log_tail(self, lines: int = 15) -> str:
        if not self.log_path or not self.log_path.exists():
            return ""
        return "\n".join(self.log_path.read_text(errors="replace").splitlines()[-lines:])

    def stop(self, timeout_s: float = 10.0) -> int | None:
        """SIGINT (lets ros2 bag write its metadata), then SIGTERM, then SIGKILL. Returns the exit code."""
        if self._process is None:
            return None
        if self._process.poll() is None:
            for sig, wait in ((signal.SIGINT, timeout_s), (signal.SIGTERM, 3.0), (signal.SIGKILL, 3.0)):
                try:
                    os.killpg(self._process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self._process.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
        code = self._process.poll()
        if self._log_file and not self._log_file.closed:
            self._log_file.close()
        self._move_log_into_bag()
        return code

    def _move_log_into_bag(self) -> None:
        if self.log_path and self.log_path.exists() and self.path and self.path.is_dir():
            target = self.path / "recorder.log"
            self.log_path.replace(target)
            self.log_path = target


# --------------------------------------------------------------------------------------------------------------
# sysid_record: record with the same naming and topics, without the commander (e.g. T13a laps with Pure Pursuit)
# --------------------------------------------------------------------------------------------------------------


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Record a sysid bag with the test plan's naming and topic list (stop with Ctrl-C)."
    )
    parser.add_argument("--test", required=True, help="test ID, e.g. T13a")
    parser.add_argument("--surface", default="unknown-surface", help="surface label, e.g. polished-concrete")
    parser.add_argument("--variant", default="default", help="variant label, e.g. 80pct or full-battery")
    parser.add_argument("--dir", default=DEFAULT_RECORD_DIR, help=f"folder for the bags (default {DEFAULT_RECORD_DIR})")
    parser.add_argument("--storage", default="mcap", help="rosbag2 storage plugin: mcap (default) or sqlite3")
    parser.add_argument("--topics", nargs="+", default=None, help="replace the default topic list")
    parser.add_argument("--extra-topics", nargs="+", default=[], help="add topics to the list")
    parser.add_argument("--note", default="", help="free text stored in sysid_run.yaml")
    parser.add_argument("--git-repo", default="~/arcus", help="repository whose commit is stored (default ~/arcus)")
    parser.add_argument("--dry-run", action="store_true", help="print the bag path and topics, record nothing")
    args = parser.parse_args(argv)

    topics = list(dict.fromkeys((args.topics or DEFAULT_TOPICS) + args.extra_topics))
    path = next_bag_path(args.dir, args.test, args.surface, args.variant)
    print(f"bag: {path}")
    print(f"topics ({len(topics)}): {' '.join(topics)}")
    if args.dry_run:
        return 0

    metadata: dict[str, Any] = {
        "kind": "manual_recording",
        "test_id": args.test,
        "surface": args.surface,
        "variant": args.variant,
        "note": args.note,
        "storage": args.storage,
        "topics": topics,
        "git_commit": git_commit(args.git_repo),
        "start_time": datetime.now().isoformat(timespec="seconds"),
    }
    recorder = BagRecorder()
    stopped = {"flag": False}

    def request_stop(*_):
        stopped["flag"] = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        recorder.start(path, topics, args.storage)
    except RecorderError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    print("recording... Ctrl-C to stop")
    while not stopped["flag"] and recorder.alive():
        time.sleep(0.2)

    unexpected = not stopped["flag"]
    code = recorder.stop()
    metadata["end_time"] = datetime.now().isoformat(timespec="seconds")
    metadata["recorder_exit_code"] = code
    if path.is_dir():
        write_metadata(path, metadata)
    if unexpected:
        print(f"error: ros2 bag record stopped by itself (exit code {code}):\n{recorder.log_tail()}", file=sys.stderr)
        return 1
    print(f"saved {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
