import sys
import textwrap
import time
from datetime import datetime

import pytest
import yaml

from arcus_sysid.recorder import (
    METADATA_FILE,
    BagRecorder,
    RecorderError,
    main,
    next_bag_path,
    sanitize,
    write_metadata,
)

# Stands in for `ros2 bag record`: creates the -o folder, then exits cleanly on SIGINT like the real one.
FAKE_RECORDER = textwrap.dedent(
    """
    import pathlib, signal, sys, time
    out = pathlib.Path(sys.argv[sys.argv.index("-o") + 1])
    out.mkdir()
    print("Recording...", flush=True)
    def stop(*_):
        (out / "metadata.yaml").write_text("topics: " + " ".join(sys.argv[sys.argv.index("-o") + 2:]))
        sys.exit(0)
    signal.signal(signal.SIGINT, stop)
    while True:
        time.sleep(0.05)
    """
)


@pytest.fixture
def fake_command(tmp_path):
    script = tmp_path / "fake_recorder.py"
    script.write_text(FAKE_RECORDER)
    return [sys.executable, str(script)]


def test_sanitize():
    assert sanitize("Polished Concrete") == "polished-concrete"
    assert sanitize("full_battery") == "full-battery"
    assert sanitize("  ") == "unknown"
    assert sanitize("80%/half") == "80half"


def test_next_bag_path_numbers_runs(tmp_path):
    day = datetime(2026, 12, 10)
    first = next_bag_path(tmp_path, "T08", "polished concrete", "full_battery", day)
    assert first.name == "20261210_polished-concrete_T08_full-battery_01"
    first.mkdir()
    (tmp_path / "20261210_polished-concrete_T08_full-battery_07").mkdir()
    (tmp_path / "20261210_polished-concrete_T09_full-battery_09").mkdir()  # other test: ignored
    assert next_bag_path(tmp_path, "T08", "Polished-Concrete", "full-battery", day).name.endswith("_08")


def test_write_metadata(tmp_path):
    path = write_metadata(tmp_path / "bag", {"test_id": "T08", "segments_completed": 3})
    assert path.name == METADATA_FILE
    assert yaml.safe_load(path.read_text()) == {"test_id": "T08", "segments_completed": 3}


def test_recorder_start_and_stop(tmp_path, fake_command):
    bag = tmp_path / "bags" / "run_01"
    rec = BagRecorder(fake_command)
    rec.start(bag, ["/drive", "/tf"], storage="mcap")
    deadline = time.time() + 5
    while not bag.is_dir() and time.time() < deadline:
        time.sleep(0.02)
    assert rec.alive() and bag.is_dir()
    assert rec.stop(timeout_s=5) == 0
    assert not rec.alive()
    assert (bag / "metadata.yaml").read_text() == "topics: -s mcap /drive /tf"
    assert "Recording..." in (bag / "recorder.log").read_text()  # log moved into the bag folder


def test_recorder_refuses_existing_folder(tmp_path, fake_command):
    (tmp_path / "run_01").mkdir()
    with pytest.raises(RecorderError, match="already exists"):
        BagRecorder(fake_command).start(tmp_path / "run_01", ["/drive"])


def test_recorder_reports_missing_executable(tmp_path):
    with pytest.raises(RecorderError, match="cannot run"):
        BagRecorder(["/nonexistent/ros2"]).start(tmp_path / "run_01", ["/drive"])


def test_recorder_detects_early_exit(tmp_path):
    rec = BagRecorder([sys.executable, "-c", "import sys; print('no storage plugin mcap'); sys.exit(1)"])
    rec.start(tmp_path / "run_01", ["/drive"], storage="mcap")
    deadline = time.time() + 5
    while rec.alive() and time.time() < deadline:
        time.sleep(0.02)
    assert rec.returncode() == 1
    assert "no storage plugin" in rec.log_tail()
    rec.stop()


def test_cli_dry_run(tmp_path, capsys):
    assert main(["--test", "T13a", "--surface", "Polished Concrete", "--dir", str(tmp_path),
                 "--extra-topics", "/car_state", "--dry-run"]) == 0
    out = capsys.readouterr().out
    assert "_polished-concrete_T13a_default_01" in out
    assert "/car_state" in out and "/drive" in out
    assert not any(tmp_path.iterdir())
