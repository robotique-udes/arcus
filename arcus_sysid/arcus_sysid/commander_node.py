"""sysid_commander: plays a system identification profile through arcus_master.

Publishes the command on /sysid/drive (a dedicated arcus_master source, below the gamepad and the safety
emergency brake), a heartbeat on /node_error_code (source SYSID) and segment markers on /sysid/marker.
Commands only go through while the dead-man button is held; releasing it aborts the current segment.
By default it also records a bag (`ros2 bag record`) named after the test plan, with a sysid_run.yaml describing
the run; the run can only start once the recorder is up.

    ros2 launch arcus_sysid commander.launch.py profile:=T08_servo_steps
"""

from __future__ import annotations

import shutil
import time
from datetime import datetime
from pathlib import Path

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from arcus_msgs.msg import ErrorCode, SysidMarker
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .profiles import ProfileError, load_profile, resolve_profile_path, segment_params_json
from .recorder import (
    DEFAULT_RECORD_DIR,
    DEFAULT_REQUIRED_TOPICS,
    DEFAULT_TOPICS,
    PROFILE_COPY_FILE,
    BagRecorder,
    RecorderError,
    git_commit,
    next_bag_path,
    write_metadata,
)
from .runner import Event, Runner, State

_MARKER_EVENTS = {
    Event.RUN_START: SysidMarker.RUN_START,
    Event.SEGMENT_START: SysidMarker.SEGMENT_START,
    Event.SEGMENT_END: SysidMarker.SEGMENT_END,
    Event.SEGMENT_ABORT: SysidMarker.SEGMENT_ABORT,
    Event.RUN_END: SysidMarker.RUN_END,
}


class SysidCommander(Node):
    def __init__(self):
        super().__init__("sysid_commander")

        profile_name = self.declare_parameter("profile", "").value
        profiles_dir = self.declare_parameter("profiles_dir", "").value
        max_speed = self.declare_parameter("max_speed", 3.0).value
        max_steering = self.declare_parameter("max_steering", 0.40).value
        on_release = self.declare_parameter("on_release", "retry").value
        self._deadman_timeout_s = self.declare_parameter("deadman_timeout_s", 0.3).value
        self._stop_hold_s = self.declare_parameter("stop_hold_s", 0.5).value
        heartbeat_period_s = self.declare_parameter("heartbeat_period_s", 0.05).value
        drive_topic = self.declare_parameter("drive_topic", "/sysid/drive").value
        marker_topic = self.declare_parameter("marker_topic", "/sysid/marker").value
        deadman_topic = self.declare_parameter("deadman_topic", "/deadman_active").value
        error_topic = self.declare_parameter("node_error_topic", "/node_error_code").value

        self._record = self.declare_parameter("record", True).value
        record_dir = self.declare_parameter("record_dir", DEFAULT_RECORD_DIR).value
        self._surface = self.declare_parameter("surface", "unknown-surface").value
        self._variant = self.declare_parameter("variant", "default").value
        self._note = self.declare_parameter("note", "").value
        self._storage = self.declare_parameter("storage", "mcap").value
        self._record_topics = list(self.declare_parameter("record_topics", DEFAULT_TOPICS).value)
        self._required_topics = list(self.declare_parameter("required_topics", DEFAULT_REQUIRED_TOPICS).value)
        self._discovery_wait_s = self.declare_parameter("discovery_wait_s", 1.0).value
        self._record_warmup_s = self.declare_parameter("record_warmup_s", 2.0).value
        self._git_repo = self.declare_parameter("git_repo", "~/arcus").value

        if not profile_name:
            raise ProfileError("parameter 'profile' is required (a profile name or a path to a YAML file)")
        self.profile = load_profile(resolve_profile_path(profile_name, profiles_dir or None))
        self.profile.validate(max_speed=max_speed, max_steering=max_steering)
        self.runner = Runner(self.profile, on_release=on_release)
        self.run_id = datetime.now().strftime("%Y%m%d-%H%M%S")
        self._parameters = {
            "max_speed": max_speed,
            "max_steering": max_steering,
            "on_release": on_release,
            "deadman_timeout_s": self._deadman_timeout_s,
        }

        self._deadman_pressed = False
        self._deadman_stamp_s = -1.0
        self._done_since_s: float | None = None
        self._last_state = self.runner.state
        self.finished = False
        self.exit_code = 0

        # Recording: discover topics, start the recorder, wait for it to come up, then allow the run to start.
        self.recorder: BagRecorder | None = None
        self.bag_path: Path | None = Path(next_bag_path(record_dir, self.profile.test_id, self._surface,
                                                        self._variant)) if self._record else None
        self._phase = "discovering" if self._record else "ready"
        self._phase_since_s = self._now_s()
        self._missing_topics: list[str] = []
        self._start_time = datetime.now().isoformat(timespec="seconds")
        self._counts = {"completed": 0, "aborted": 0}
        self._outcome = {"status": "not_started", "reason": ""}

        self._drive_pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
        self._marker_pub = self.create_publisher(SysidMarker, marker_topic, 10)
        self._error_pub = self.create_publisher(ErrorCode, error_topic, 10)
        self.create_subscription(Bool, deadman_topic, self._on_deadman, 10)
        self.create_service(Trigger, "/sysid/stop", self._on_stop)

        self.create_timer(1.0 / self.profile.rate_hz, self._tick)
        self.create_timer(heartbeat_period_s, self._heartbeat)

        p = self.profile
        self.get_logger().info(
            f"Profile {p.name} (test {p.test_id}, hash {p.hash}): {len(p.segments)} segments, "
            f"{p.total_duration:.1f} s, about {p.distance():.0f} m, run {self.run_id}"
        )
        if self._record:
            self.get_logger().info(f"Recording to {self.bag_path} once the topics are discovered...")
        else:
            self.get_logger().warn("Recording disabled (record:=false).")
            self.get_logger().info("Release and press the dead-man button to start.")

    # ---------------------------------------------------------------------------------------------- callbacks

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_deadman(self, msg: Bool) -> None:
        self._deadman_pressed = bool(msg.data)
        self._deadman_stamp_s = self._now_s()

    def _deadman_ok(self, now: float) -> bool:
        # The dead-man state is only published with gamepad messages: treat a stale value as released.
        return self._deadman_pressed and (now - self._deadman_stamp_s) <= self._deadman_timeout_s

    def _on_stop(self, _request, response):
        events = self.runner.stop()
        self._publish_events(events)
        self._set_outcome("stopped", "/sysid/stop service")
        response.success = True
        response.message = "sysid run stopped"
        self.get_logger().warn("Run stopped by /sysid/stop")
        return response

    def _tick(self) -> None:
        now = self._now_s()
        if self._phase != "ready":
            self._publish_drive(0.0, 0.0)  # hold the car still while the recorder starts
            self._prepare_recording(now)
            return
        if self.recorder is not None and not self.recorder.alive() and self.runner.state != State.DONE:
            self._fail(f"ros2 bag record stopped unexpectedly (exit code {self.recorder.returncode()}):\n"
                       f"{self.recorder.log_tail()}")
            return

        if self.runner.state == State.DONE:
            self._publish_drive(0.0, 0.0)
            if self._done_since_s is None:
                self._done_since_s = now
            elif now - self._done_since_s >= self._stop_hold_s:
                self.finished = True
            return

        result = self.runner.step(now, self._deadman_ok(now))
        self._publish_drive(result.steering, result.speed)
        self._publish_events(result.events)
        self._log_state_change()

    # ---------------------------------------------------------------------------------------------- recording

    def _prepare_recording(self, now: float) -> None:
        if self._phase == "discovering":
            if now - self._phase_since_s < self._discovery_wait_s:
                return
            available = {name for name, _ in self.get_topic_names_and_types()}
            missing_required = [t for t in self._required_topics if t not in available]
            self._missing_topics = [t for t in self._record_topics if t not in available]
            if missing_required:
                self._fail(f"required topics not published: {', '.join(missing_required)}. "
                           "Start the car stack (arcus_master, drive_controller, localization) first.")
                return
            if self._missing_topics:
                self.get_logger().warn(f"not published (recorded if they appear): {', '.join(self._missing_topics)}")
            self.recorder = BagRecorder()
            try:
                self.recorder.start(self.bag_path, self._record_topics, self._storage)
            except RecorderError as exc:
                self._fail(str(exc))
                return
            self._phase, self._phase_since_s = "starting", now
            return

        if self._phase == "starting":
            if not self.recorder.alive():
                hint = " (is the MCAP plugin installed? otherwise use storage:=sqlite3)" if self._storage == "mcap" else ""
                self._fail(f"ros2 bag record exited with code {self.recorder.returncode()}{hint}:\n"
                           f"{self.recorder.log_tail()}")
                return
            if now - self._phase_since_s < self._record_warmup_s:
                return
            if self.profile.source and self.bag_path.is_dir():
                shutil.copyfile(self.profile.source, self.bag_path / PROFILE_COPY_FILE)
            self._set_outcome("running", "")
            self._phase = "ready"
            self.get_logger().info(f"Recording to {self.bag_path}")
            self.get_logger().info("Release and press the dead-man button to start.")

    def _set_outcome(self, status: str, reason: str) -> None:
        if self._outcome["status"] in ("stopped", "failed", "interrupted") and status != "failed":
            return  # keep the first reason the run ended early
        self._outcome = {"status": status, "reason": reason}
        self._write_metadata()

    def _write_metadata(self, recorder_exit_code: int | None = None) -> None:
        if self.bag_path is None or not self.bag_path.is_dir():
            return
        p = self.profile
        write_metadata(self.bag_path, {
            "kind": "sysid_commander",
            "run_id": self.run_id,
            "test_id": p.test_id,
            "profile": {"name": p.name, "hash": p.hash, "source": p.source, "description": p.description,
                        "segments": len(p.segments), "duration_s": round(p.total_duration, 3)},
            "surface": self._surface,
            "variant": self._variant,
            "note": self._note,
            "git_commit": git_commit(self._git_repo),
            "parameters": self._parameters,
            "storage": self._storage,
            "topics": self._record_topics,
            "missing_topics_at_start": self._missing_topics,
            "start_time": self._start_time,
            "end_time": datetime.now().isoformat(timespec="seconds"),
            "outcome": {**self._outcome, "segments_completed": self._counts["completed"],
                        "segments_aborted": self._counts["aborted"]},
            "recorder_exit_code": recorder_exit_code,
        })

    def _fail(self, message: str) -> None:
        self.get_logger().fatal(message)
        self._publish_events(self.runner.stop())
        self._set_outcome("failed", message)
        self.exit_code = 1
        self.finished = True

    def finalize(self, interrupted: bool = False) -> None:
        """Stop the recorder after the last markers are written, then complete sysid_run.yaml."""
        if interrupted:
            self._set_outcome("interrupted", "Ctrl-C or shutdown")
        elif self._outcome["status"] == "running":
            self._set_outcome("completed", "end of profile")
        if self.recorder is None:
            return
        time.sleep(0.3)  # let the recorder receive the last markers and zero commands
        code = self.recorder.stop()
        self._write_metadata(recorder_exit_code=code)
        self.get_logger().info(f"Bag saved: {self.bag_path} (recorder exit code {code})")

    def _heartbeat(self) -> None:
        msg = ErrorCode()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.source = ErrorCode.SYSID
        msg.error_code = ErrorCode.OK
        self._error_pub.publish(msg)

    # ---------------------------------------------------------------------------------------------- publishing

    def _publish_drive(self, steering: float, speed: float) -> None:
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "ego_racecar/base_link"
        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)
        self._drive_pub.publish(msg)

    def _publish_events(self, events) -> None:
        for event, segment in events:
            msg = SysidMarker()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.event = _MARKER_EVENTS[event]
            msg.test_id = self.profile.test_id
            msg.profile_name = self.profile.name
            msg.profile_hash = self.profile.hash
            msg.run_id = self.run_id
            if segment is None:
                msg.segment_index = -1
            else:
                msg.segment_index = segment.index
                msg.segment_name = segment.name
                msg.segment_duration = float(segment.duration)
                msg.params_json = segment_params_json(segment)
            self._marker_pub.publish(msg)
            self._log_event(event, segment)
            if event == Event.SEGMENT_END:
                self._counts["completed"] += 1
            elif event == Event.SEGMENT_ABORT:
                self._counts["aborted"] += 1

    def _log_event(self, event: Event, segment) -> None:
        n = len(self.profile.segments)
        log = self.get_logger()
        if event == Event.SEGMENT_START:
            log.info(f"[{segment.index + 1}/{n}] {segment.name} ({segment.duration:.2f} s)")
        elif event == Event.SEGMENT_ABORT:
            action = "retried" if self.runner.on_release == "retry" else "skipped"
            log.warn(f"[{segment.index + 1}/{n}] {segment.name} aborted (dead-man released), it will be {action}")
        elif event == Event.RUN_END:
            log.info("Run finished.")

    def _log_state_change(self) -> None:
        state = self.runner.state
        if state == self._last_state:
            return
        self._last_state = state
        if state == State.WAITING and self.runner.segment is not None:
            seg = self.runner.segment
            self.get_logger().info(
                f"Paused. Next: [{seg.index + 1}/{len(self.profile.segments)}] {seg.name}. "
                "Release and press the dead-man button to continue."
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    try:
        node = SysidCommander()
    except ProfileError as exc:
        rclpy.logging.get_logger("sysid_commander").fatal(str(exc))
        rclpy.try_shutdown()
        raise SystemExit(1) from exc

    interrupted = False
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        interrupted = not node.finished
    except (KeyboardInterrupt, ExternalShutdownException):
        interrupted = True
        try:
            node._publish_events(node.runner.stop())  # best effort: the context may already be shut down
        except Exception:
            pass
    finally:
        node.finalize(interrupted=interrupted)
        node.destroy_node()
        rclpy.try_shutdown()
    if node.exit_code:
        raise SystemExit(node.exit_code)


if __name__ == "__main__":
    main()
