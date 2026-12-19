"""Read the plumb-line suspension point from TF during pendant-managed freedrive."""
import argparse
from collections import deque
import os
import select
import sys
import tempfile
import time

import numpy as np
import yaml

from workspace_capture import ROOT, placement


TRUTH = ROOT / "workspace_truth.yaml"


def tool_pose(transform, offset):
    t, q = transform.translation, transform.rotation
    quat = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm(quat)
    if not np.isfinite(norm) or norm < 1e-8:
        raise ValueError("Invalid tool0 quaternion")
    quat /= norm
    axis, w = quat[:3], quat[3]
    point = np.array([t.x, t.y, t.z]) + offset + 2*np.cross(axis, np.cross(axis, offset) + w*offset)
    tilt = np.degrees(np.arccos(np.clip(2*(axis[0]**2 + axis[1]**2) - 1, -1, 1)))
    return point, quat, tilt


def steady(history):
    if len(history) < 5 or history[-1][0] - history[0][0] < .4:
        return False
    points = np.array([p for _, p, _, _ in history])
    return (np.max(np.ptp(points, axis=0)) < .0005
            and all(abs(q @ history[-1][2]) >= np.cos(np.radians(.05))
                    for _, _, q, _ in history))


def save(letter, original, samples):
    data = yaml.safe_load(original)
    row = data["placements"][letter]
    for tag, readings in samples.items():
        row[f"tag{tag}"] = np.median(readings, axis=0).round(7).tolist()
    placement(data, letter)
    if TRUTH.read_text() != original:
        raise RuntimeError("workspace_truth.yaml changed during measurement; not overwriting.")
    # Replace just this placement, preserving comments and all other slots.
    entries = dict((k.value, v) for k, v in yaml.compose(original).value)["placements"]
    value = next(v for k, v in entries.value if k.value == letter)
    text = yaml.safe_dump(row, default_flow_style=True, sort_keys=False, width=1000).strip()
    updated = original[:value.start_mark.index] + text + original[value.end_mark.index:]
    if yaml.safe_load(updated) != data:
        raise ValueError("Unexpected YAML layout; no changes written")
    with tempfile.NamedTemporaryFile("w", dir=TRUTH.parent, delete=False) as tmp:
        tmp.write(updated)
    os.replace(tmp.name, TRUTH)


def measure(args):
    import rclpy
    from tf2_ros import Buffer, TransformException, TransformListener

    original = TRUTH.read_text()
    row = yaml.safe_load(original)["placements"][args.location]
    if any(v is not None for key in ("tag5", "tag2") for v in row[key]):
        if input(f"Slot {args.location} already has data. Type replace to remeasure: ") != "replace":
            return
    offset = np.array(args.offset_mm) * .001
    if not np.isfinite(offset).all():
        raise ValueError("Offset must be finite.")
    print(f"Read-only TF. Suspension offset in tool0 (mm): {args.offset_mm}. Use pendant freedrive.")
    print("Enter = record prompted tag | 5 or 2 = add sample | u5/u2 = undo | r5/r2 = clear")
    print("s = save medians and exit | q = discard and exit. Let the plumb line settle first.")
    rclpy.init()
    node = rclpy.create_node("workspace_measure")
    buffer = Buffer()
    listener = TransformListener(buffer, node, spin_thread=True)
    history = deque()
    samples = {5: [], 2: []}
    target = 5
    deadline = time.monotonic() + 5
    try:
        while rclpy.ok():
            try:
                tf = buffer.lookup_transform("base_link", "tool0", rclpy.time.Time())
                stamp = rclpy.time.Time.from_msg(tf.header.stamp)
                fresh = 0 <= (node.get_clock().now() - stamp).nanoseconds <= 250_000_000
            except TransformException:
                fresh = False
            if not fresh:
                if history or time.monotonic() >= deadline:
                    raise RuntimeError("No fresh base_link → tool0 TF. Check driver and frame names.")
                time.sleep(.05)
                continue
            now = stamp.nanoseconds / 1e9
            if not history or now > history[-1][0]:
                history.append((now, *tool_pose(tf.transform, offset)))
            while history and now - history[0][0] > .65:
                history.popleft()
            _, point, _, tilt = history[-1]
            ready = steady(history)
            print(f"\rSuspension XYZ {point[0]:+.5f} {point[1]:+.5f} {point[2]:+.5f} m | tilt {tilt:.2f}° "
                  f"| {'READY' if ready else 'HOLD '} | ID {target} > ", end="", flush=True)
            if not select.select([sys.stdin], [], [], .05)[0]:
                continue
            line = sys.stdin.readline()
            if not line or line.strip() == "q":
                return
            cmd = line.strip() or str(target)
            if cmd in ("5", "2"):
                if not ready:
                    print("\nHold still and wait for READY.")
                    continue
                tag = int(cmd)
                samples[tag].append(np.median([p[:2] for _, p, _, _ in history], axis=0))
                target = 2 if tag == 5 else 5
                history.clear()
            elif cmd in ("u5", "u2", "r5", "r2"):
                tag = int(cmd[1])
                if cmd.startswith("r"):
                    samples[tag].clear()
                elif samples[tag]:
                    samples[tag].pop()
            elif cmd == "s" and all(samples.values()):
                try:
                    save(args.location, original, samples)
                except ValueError as exc:
                    print(f"\n{exc}")
                    continue
                print(f"\nSaved {TRUTH.name} slot {args.location}.")
                return
            else:
                print("\nRecord both tags before saving. Use 5, 2, u5/u2, r5/r2, s or q.")
                continue
            centers = {}
            for tag, readings in samples.items():
                if readings:
                    centers[tag] = np.median(readings, axis=0)
                    spread = np.linalg.norm(readings - centers[tag], axis=1).max()
                    print(f"\nID {tag}: n={len(readings)}, XY {centers[tag]}, max deviation {1000*spread:.2f} mm")
            if len(centers) == 2:
                print(f"5–2: {1000*np.linalg.norm(centers[5]-centers[2]):.2f} mm; expected 147.2 ± 3 mm")
    finally:
        listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("location", choices=list("ABCDEFGH"))
    parser.add_argument("--manual", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--offset-mm", type=float, nargs=3, default=[0, 0, 140.1],
                        help="Suspension point in tool0 axes, mm (default: 0 0 140.1)")
    try:
        measure(parser.parse_args())
    except KeyboardInterrupt:
        sys.exit("Interrupted.")
    except (OSError, RuntimeError, ValueError, KeyError, yaml.YAMLError) as exc:
        sys.exit(f"Measurement stopped: {exc}")
