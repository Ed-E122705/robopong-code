"""Replay a throw config unchanged, with the ball held at a different distance from the flange.

The joint trajectory comes from the config as it is (its own tcp_offset_m). Only the sim's ball
and pads move, so this shows what the old swing does with a longer or shorter gripper. The pads
are still the Hand-E's: the three-finger cage and its release are not modelled.

  python3 src/ur7e_sim/replay_ball_offset.py --ball 0.2125                 # table for every range
  python3 src/ur7e_sim/replay_ball_offset.py --ball 0.2125 --range 1.2 --view   (mjpython on macOS)
  --mount 0.72   base height above the floor (the sim's default is 0.9)
"""
import argparse
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import hande_model  # noqa: E402
import play_fitted as pf  # noqa: E402
import playground as pg  # noqa: E402

CONFIG = ROOT.parent / 'ur7e_throw' / 'config' / 'Nov24_sts' / 'throw_range_v6_0p8_to_1p7m.yaml'
SIM_BALL_M = 0.1425  # flange -> grasp_center in hande_model.py
SIM_MOUNT_M = 0.9
_scene_xml = hande_model.scene_xml
LATE_MS = (-60, -30, 0, 30)


def move_ball(ball_m, mount_m):
    """Shift the grasp site and both fingers along the tool axis, and set the base height."""
    delta = ball_m - SIM_BALL_M

    def scene_xml():
        xml = _scene_xml()
        for old, new, count in (
                ('pos="0 0 0.1325"', f'pos="0 0 {0.1325 + delta:.4f}"', 1),
                ('pos="0 0 0.099"', f'pos="0 0 {0.099 + delta:.4f}"', 2),
                (f'name="robot_mount" pos="0 0 {SIM_MOUNT_M}"', f'name="robot_mount" pos="0 0 {mount_m}"', 1)):
            if xml.count(old) != count:
                raise SystemExit(f'hande_model.py changed: expected {count} x {old}')
            xml = xml.replace(old, new)
        return xml
    hande_model.scene_xml = scene_xml


def distance(position):
    return math.hypot(position[0], position[1])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', type=Path, default=CONFIG)
    ap.add_argument('--ball', type=float, default=0.2125, help='flange to ball centre, m (0.1425 = the sim Hand-E grip point; measured custom gripper is 7 cm further out)')
    ap.add_argument('--mount', type=float, default=SIM_MOUNT_M, help='base height above the floor, m')
    ap.add_argument('--range', type=float, dest='range_m', help='one table range (default: all)')
    ap.add_argument('--view', action='store_true', help='open the MuJoCo window (table configs need --range)')
    args = ap.parse_args()
    move_ball(args.ball, args.mount)
    table = (yaml.safe_load(args.config.read_text()).get('throw_ranges') or {}).get('table')
    # A single-throw file has no table: play it as it is (range None).
    ranges = [args.range_m] if args.range_m is not None or not table else [row['range_m'] for row in table]
    if args.view and len(ranges) > 1:
        ap.error('--view needs --range for a table config')
    scene = pg.Scene()
    print(f'{args.config.parent.name}/{args.config.name}: ball {args.ball} m from flange, base {args.mount} m up')
    print('landing distance from the base axis, m')
    print('range | contact sim: lands, leaves at | ideal release, ms after the planned instant: '
          + ' '.join(f'{ms:+d}' for ms in LATE_MS))
    for r in ranges:
        plan = pf.load_plan(args.config, range_m=r)[0]
        report, _ = pf.play(config_path=args.config, show=args.view, range_m=r)
        landing, separation = report['landing'], report['separation']
        sim = 'no landing' if not landing else (
            f"{distance(landing['ball_position_m']):.2f} m, "
            f"{(separation['time_s'] - plan.release_time) * 1000:+.0f} ms")
        ideal = []
        for ms in LATE_MS:
            q, qd, _ = plan.state(plan.release_time + ms / 1000)
            ideal.append(distance(pg.drag_flight(*scene.release_state(q, qd))[0]))
        print(f'{"file" if r is None else format(r, ".2f"):>5} | {sim:>29} | ' + '  '.join(f'{d:.2f}' for d in ideal), flush=True)


if __name__ == '__main__':
    main()
