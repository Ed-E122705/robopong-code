"""Record a perception dataset: raw camera frames plus the camera pose, at every stop of a sweep.

Sweeps shoulder_pan_joint over the same window as the alignment scan (search.shoulder_pan_min/max
in alignment.yaml, starting from poses.search) and, at each stop, waits for the arm to settle and
saves N grayscale frames (lossless PNG), the aligned depth frame if one is published, and the
base_link -> camera transform at each frame's timestamp. Every tag in view is recorded at once.

Nothing is estimated here: perception_eval runs every estimation method on the same frames
afterwards, so the methods are compared on identical data.

    ros2 run aruco_throw_alignment perception_capture --execute --out runs/exp1
    ros2 run aruco_throw_alignment perception_capture --out runs/still   # no motion: frames here
"""
import argparse
import collections
import json
import math
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import TransformException

from aruco_throw_alignment.alignment_node import SAFE_SPEED, AlignmentNode, finish, init_ros
from aruco_throw_alignment.config import ConfigError, load_config
from aruco_throw_alignment.perception_eval import capture_ids


class PerceptionCapture(AlignmentNode):
    def __init__(self, config, execute, out_dir, frames_per_stop, step_rad, passes,
                 depth_topic, settle_seconds):
        super().__init__(config, execute=execute, assume_yes=False)
        self.out_dir = Path(out_dir)
        self.frames_per_stop = frames_per_stop
        self.step_rad = step_rad
        self.passes = passes
        self.settle_seconds = settle_seconds
        self.camera_info_message = None
        self.collect_after = None
        self.collected = []
        self.depth_messages = collections.deque(maxlen=frames_per_stop + 5)
        self.depth_topic = depth_topic
        if depth_topic:
            self.create_subscription(Image, depth_topic, lambda msg: self.depth_messages.append(msg),
                                     qos_profile_sensor_data)
        self.frame_count = 0
        self.tags_seen = collections.Counter()

    # Keep the full CameraInfo and every image after the collection start time.
    def _on_camera_info(self, message):
        super()._on_camera_info(message)
        if self.camera_info_received and self.camera_info_message is None:
            self.camera_info_message = message

    def _on_image(self, message):
        if self.collect_after is not None and _seconds(message.header.stamp) > self.collect_after:
            self.collected.append(message)
            # Detection runs once when writing the burst. Keep callbacks free for depth and TF.
            return
        super()._on_image(message)

    def _settle(self):
        """Wait until every joint is still for settle_seconds (at most 4 s)."""
        limit = float(self.raw["centering"]["stationary_velocity_rad_s"])
        deadline = time.monotonic() + 4.0
        still_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            moving = self.velocities is None or any(abs(v) > limit for v in self.velocities)
            if moving:
                still_since = None
            elif still_since is None:
                still_since = time.monotonic()
            elif time.monotonic() - still_since >= self.settle_seconds:
                return True
        self.get_logger().warn("Arm did not report still joints within 4 s; capturing anyway")
        return False

    def _camera_transform(self, stamp):
        frames = self.raw["frames"]
        for when, source in ((Time.from_msg(stamp), "stamp"), (Time(), "latest")):
            try:
                t = self.tf_buffer.lookup_transform(
                    frames["base"], frames["camera"], when, timeout=Duration(seconds=0.2)
                )
            except TransformException:
                continue
            tr, ro = t.transform.translation, t.transform.rotation
            return {"translation": [tr.x, tr.y, tr.z],
                    "quaternion_xyzw": [ro.x, ro.y, ro.z, ro.w]}, source
        return None, None

    def _matching_depth(self, stamp):
        if not self.depth_messages:
            return None
        target = _seconds(stamp)
        best = min(self.depth_messages, key=lambda m: abs(_seconds(m.header.stamp) - target))
        return best if abs(_seconds(best.header.stamp) - target) <= 0.05 else None

    def _check_streams(self):
        """Require a fresh, usable image pair before starting a sweep."""
        self.collect_after = _seconds(self.get_clock().now().to_msg())
        deadline = time.monotonic() + 8
        try:
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
                if not self.collected:
                    continue
                self.collected = self.collected[-5:]
                color = self.collected[0]
                depth = self._matching_depth(color.header.stamp)
                if self.depth_topic and depth is None:
                    continue
                gray = self.bridge.imgmsg_to_cv2(color, desired_encoding="mono8")
                info = self.camera_info_message
                if gray.shape != (info.height, info.width):
                    raise SystemExit("Color frame size disagrees with camera intrinsics.")
                if depth is not None:
                    image = self.bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
                    if image.shape != gray.shape or image.dtype != np.uint16:
                        raise SystemExit("Expected aligned 16-bit depth at the color resolution.")
                self.get_logger().info(f"Camera check passed: {info.width}x{info.height}, "
                                       f"matched depth: {depth is not None}")
                return
            raise SystemExit("No fresh color frame with the requested depth stream. Check camera launch/USB.")
        finally:
            self.collect_after = None
            self.collected.clear()

    def _capture_stop(self, stop, meta, expected):
        self._settle()
        self.collected = []
        self.collect_after = _seconds(self.get_clock().now().to_msg())
        deadline = time.monotonic() + max(5.0, self.frames_per_stop / 10 + 2)
        while (rclpy.ok() and len(self.collected) < self.frames_per_stop
               and time.monotonic() < deadline):
            rclpy.spin_once(self, timeout_sec=0.02)
        # Let the final aligned depth message arrive before saving this stop.
        if self.depth_topic and self.collected:
            stamp = self.collected[-1].header.stamp
            until = time.monotonic() + .12
            while rclpy.ok() and time.monotonic() < until and self._matching_depth(stamp) is None:
                rclpy.spin_once(self, timeout_sec=.01)
        self.collect_after = None
        frames = self.collected[: self.frames_per_stop]
        if len(frames) < self.frames_per_stop:
            self.get_logger().warn(f"Stop {stop}: only {len(frames)} frames arrived")
        stop_tags = set()
        scores = []
        depths = 0
        for index, message in enumerate(frames):
            transform, source = self._camera_transform(message.header.stamp)
            if transform is None:
                self.get_logger().warn(f"Stop {stop} frame {index}: no base->camera TF, skipped")
                continue
            name = f"s{stop:03d}_f{index}"
            gray = self.bridge.imgmsg_to_cv2(message, desired_encoding="mono8")
            if not cv2.imwrite(str(self.out_dir / "frames" / f"{name}.png"), gray):
                raise OSError(f"Failed to save {name}")
            depth_name = None
            depth = self._matching_depth(message.header.stamp)
            if depth is not None:
                depth_name = f"depth/{name}.png"
                image = self.bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
                if not cv2.imwrite(str(self.out_dir / depth_name), image.astype(np.uint16)):
                    raise OSError(f"Failed to save {depth_name}")
                depths += 1
            try:
                detections = self.detector.detect(gray)
            except (cv2.error, ValueError) as exc:
                self.get_logger().warn(f"Live detection failed for {name}; saving for replay: {exc}")
                detections = {}
            offsets = [abs(d.horizontal_error_rad) for tag, d in detections.items() if tag in expected]
            scores.append((len(offsets), -sum(offsets)))
            self.tags_seen.update(detections.keys())
            stop_tags.update(detections.keys())
            meta.write(json.dumps({
                "frame": f"frames/{name}.png",
                "depth": depth_name,
                "stop": stop,
                "stamp": _seconds(message.header.stamp),
                "joints": list(self.positions) if self.positions is not None else None,
                "T_base_camera": transform,
                "tf_source": source,
                "live_tags": sorted(int(k) for k in detections),
                "horizontal_error_rad": {str(k): float(d.horizontal_error_rad) for k, d in detections.items()
                                         if d.reprojection_error_px <= self.raw["estimation"]["max_reprojection_error_px"]},
            }) + "\n")
            meta.flush()
            self.frame_count += 1
        self.get_logger().info(
            "STOP %d: pan=%.3f rad, saved %d/%d frames, %d depth, tags %s"
            % (stop, self.positions[self.config.shoulder_index], len(scores), self.frames_per_stop,
               depths, sorted(stop_tags))
        )
        return (max((n for n, _ in scores), default=0), sum(n for n, _ in scores),
                sum(x for _, x in scores)), stop_tags

    def _write_session(self, pans):
        info = self.camera_info_message
        session = {
            "created": datetime.now().isoformat(timespec="seconds"),
            "camera_info": {
                "K": list(info.k), "D": list(info.d), "width": info.width,
                "height": info.height, "distortion_model": info.distortion_model,
            },
            "markers": self.raw["markers"],
            "frames": self.raw["frames"],
            "camera_mount": self.raw["camera_mount"],
            "search_pose": list(self.config.search_pose),
            "estimation": self.raw["estimation"],
            "pan_stops": pans,
            "frames_per_stop": self.frames_per_stop,
            "depth_topic": self.depth_topic,
            "depth_units_m": 0.001,
        }
        (self.out_dir / "session.json").write_text(json.dumps(session, indent=2))

    def run(self, stationary=0, truth=None):
        expected = {int(t["id"]) for t in self.raw["markers"]["targets"]}
        if truth:
            requested = capture_ids(truth)
            if not requested <= expected:
                raise SystemExit(f"Unknown marker IDs in truth: {requested - expected}")
            expected = requested
        if not self._wait_for_startup():
            return False
        if (self.out_dir / "frames.jsonl").exists():
            raise SystemExit(f"Recording already exists: {self.out_dir}")
        self._check_streams()
        (self.out_dir / "frames").mkdir(parents=True, exist_ok=True)
        (self.out_dir / "depth").mkdir(exist_ok=True)
        search = self.raw["search"]
        low, high = float(search["shoulder_pan_min"]), float(search["shoulder_pan_max"])
        if self.execute_enabled:
            count = max(2, int(round((high - low) / self.step_rad)) + 1)
            sweep = list(np.linspace(high, low, count))
            pans = []
            for k in range(self.passes):
                pans += sweep if k % 2 == 0 else sweep[::-1]
        else:
            pans = [float(self.positions[self.config.shoulder_index])]
        self._write_session([float(p) for p in pans])
        if truth:
            shutil.copyfile(truth, self.out_dir / "ground_truth.yaml")
        if not self.depth_topic:
            self.get_logger().info("No depth topic: recording color frames only")
        self.get_logger().info(
            "RECORDING to %s: %d stops x %d frames%s"
            % (self.out_dir, len(pans), self.frames_per_stop,
               "" if self.execute_enabled else " (no motion: --execute not given)")
        )
        if self.execute_enabled:
            if not self.set_speed_slider(SAFE_SPEED):
                self.get_logger().error("Not moving: could not set the speed slider to 20 %")
                return False
            extra = ", then return to the best stop for stationary frames" if stationary else ""
            if not self._confirm(f"Move to search pose, sweep {high:.3f} to {low:.3f} rad "
                                 f"({self.passes} passes){extra}?"):
                return False
            start = list(self.config.search_pose)
            start[self.config.shoulder_index] = pans[0]
            if not self._move_with_moveit(start, "capture sweep start"):
                return False
        seconds = float(search["move_seconds"]) * max(1.0, self.step_rad / float(search["step_rad"]))
        scores = []
        coverage = [collections.Counter() for _ in range(self.passes)]
        with open(self.out_dir / "frames.jsonl", "w", encoding="utf-8") as meta:
            for stop, pan in enumerate(pans):
                if self.execute_enabled and stop > 0 and pan != pans[stop-1]:
                    target = list(self.config.search_pose)
                    target[self.config.shoulder_index] = float(pan)
                    if not self._short_joint_move(target, seconds, "Capture sweep step"):
                        return False
                self.get_logger().info(f"Recording stop {stop+1}/{len(pans)}")
                score, tags = self._capture_stop(stop, meta, expected)
                scores.append(score)
                coverage[stop * self.passes // len(pans)].update(tags)
        for i, counts in enumerate(coverage, 1):
            per_tag = {t: counts[t] for t in sorted(expected)}
            self.get_logger().info(f"Pass {i}, stops per tag: {per_tag}")
            if expected - counts.keys():
                self.get_logger().warn(f"Pass {i} missing IDs: {sorted(expected - counts.keys())}")
        if stationary and max(scores)[0] and rclpy.ok():
            best = max(range(len(scores)), key=scores.__getitem__)
            target = list(self.config.search_pose)
            target[self.config.shoulder_index] = float(pans[best])
            self.get_logger().info(f"Stationary burst: best stop {best}, {scores[best][0]}/{len(expected)} simultaneous tags")
            if pans[best] != pans[-1] and not self._move_with_moveit(target, "Return to best recorded viewpoint"):
                return False
            self.out_dir = self.out_dir / "stationary"
            (self.out_dir / "frames").mkdir(parents=True)
            (self.out_dir / "depth").mkdir()
            self.depth_messages = collections.deque(maxlen=stationary + 5)
            self.frames_per_stop = stationary
            self._write_session([float(pans[best])])
            with open(self.out_dir / "frames.jsonl", "w", encoding="utf-8") as meta:
                self._capture_stop(0, meta, expected)
            self.out_dir = self.out_dir.parent
        elif stationary:
            self.get_logger().warn("No requested tags seen; skipping stationary burst")
        seen = ", ".join(f"{k}:{v}" for k, v in sorted(self.tags_seen.items()))
        self.get_logger().info(
            f"CAPTURE DONE: {self.frame_count} frames in {self.out_dir}; "
            f"detections per tag (live, baseline detector) {seen or 'none'}."
        )
        return self.frame_count > 0


def _seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main(args=None):
    default_config = (
        get_package_share_directory("aruco_throw_alignment") + "/config/alignment.yaml"
    )
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=default_config)
    parser.add_argument("--execute", action="store_true",
                        help="Sweep the arm (otherwise record at the current pose, no motion)")
    parser.add_argument("--out", default=None,
                        help="Output folder (default perception_runs/<date_time>)")
    parser.add_argument("--frames", type=int, default=5, help="Frames per stop (default 5)")
    parser.add_argument("--stationary-frames", type=int, default=0)
    parser.add_argument("--truth", help="Measured layout to save alongside the recording")
    parser.add_argument("--step", type=float, default=None,
                        help="Pan step in rad (default search.step_rad)")
    parser.add_argument("--passes", type=int, default=1,
                        help="Sweeps; even passes go back the other way (default 1)")
    parser.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw",
                        help="Aligned depth topic; '' to skip (needs align_depth:=true at launch)")
    parser.add_argument("--settle", type=float, default=0.4,
                        help="Seconds the joints must be still before capturing (default 0.4)")
    parsed, ros_args = parser.parse_known_args(args)
    if not 0 <= parsed.stationary_frames <= 100 or (parsed.stationary_frames and not parsed.execute):
        parser.error("Use --execute for a stationary burst of 1 to 100 frames after sweeping")
    try:
        config = load_config(parsed.config)
    except ConfigError as exc:
        print(f"Configuration error: {exc}", file=sys.stderr)
        raise SystemExit(2)
    out = parsed.out or f"perception_runs/{datetime.now():%Y%m%d_%H%M%S}"
    step = parsed.step or float(config.raw["search"]["step_rad"])
    if parsed.frames < 1 or parsed.passes < 1 or step <= 0 or not math.isfinite(step):
        print("--frames, --passes and --step must be positive", file=sys.stderr)
        raise SystemExit(2)

    init_ros(ros_args)
    node = PerceptionCapture(config, parsed.execute, Path(out).resolve(), parsed.frames, step,
                             parsed.passes, parsed.depth_topic, parsed.settle)
    success = False
    try:
        success = node.run(parsed.stationary_frames, parsed.truth)
    except KeyboardInterrupt:
        node.get_logger().warn("Interrupted by operator")
    finally:
        finish(node)  # stops the arm and puts the speed slider back to 20 %
    if not success:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
