#!/usr/bin/env python3
"""Bring up and verify the custom STS3215 gripper (Waveshare adapter on /dev/ttyACM0).

Standard library + PyYAML only, no ROS: run it on the host (c105-8) or in the ros2 container.
Keep the UR7e STOPPED (it never moves the arm) and the fingers clear of hands.

  verify     the full check, step by step, PASS/FAIL per step (start here)
  scan       read-only: position, torque, mode, angle limits, voltage, temperature, load
  limits     show whether the servo angle limits allow the calibrated range; --fix rewrites them
  calibrate  torque off, move the fingers by hand to open / closed, prints the YAML to paste
  toggle     ENTER = open/close, q = torque OFF and quit (--speed in percent, default 50)
  grip       close on the ball, report accepted / contact width, suggest stroke_mm
  latency    time from the release command to the fingers opening (the throw's release path)

  scripts/gripper_check.sh verify            (from the repo root; same arguments)
  python3 lab20/src/ur7e_throw/tools/sts_gripper_check.py verify --ball
  ... --sim                                  rehearse any command with no hardware
  ... --config FILE                          a throw config with a gripper: section (type: sts3215),
                                             default lab20/src/ur7e_throw/config/sts_gripper.yaml
  ... --port /dev/ttyACM1                    override the port
"""
import argparse
import math
import os
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ur7e_throw.grip import grip_target_count  # noqa: E402
from ur7e_throw.hande import GripperError  # noqa: E402
from ur7e_throw.sts_gripper import (REG_MAX_ANGLE, REG_MIN_ANGLE, REG_TORQUE_ENABLE,  # noqa: E402
                                    StsGripper, load_gripper_section, sts_config_from_dict)

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'sts_gripper.yaml'
EMPTY_CLOSE_COUNT = 230          # ~90 % closed: short of fingertip contact for the empty test
MAX_TEMPERATURE_C = 60


# ---- setup ----

def load_gripper_config(path=DEFAULT_CONFIG, port=None):
    try:
        return load_gripper_section(path, port)
    except ValueError as exc:
        raise SystemExit(str(exc))


def open_gripper(gc, sim=False, sim_ball=False):
    if not sim:
        return StsGripper(sts_config_from_dict(gc.sts))
    from ur7e_throw.sts_sim import make_sim_gripper
    print('[sim] no hardware: a simulated gripper' + (' with a ball between the fingers' if sim_ball else ''))
    return make_sim_gripper(gc, ball=sim_ball)


def percent_to_speed(percent):
    if not 0 < percent <= 100:
        raise SystemExit('--speed is a percentage in (0, 100]')
    return max(1, round(percent / 100 * 255))


class Report:
    def __init__(self):
        self.rows = []

    def check(self, name, ok, detail=''):
        self.rows.append((name, ok))
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f': {detail}' if detail else ''), flush=True)
        return ok

    def summary(self):
        failed = [n for n, ok in self.rows if not ok]
        print('\n' + ('ALL CHECKS PASSED' if not failed else f'{len(failed)} FAILED: ' + '; '.join(failed)))
        return 0 if not failed else 1


# ---- commands ----

def print_scan(g):
    rows = g.read_status()
    for row in rows:
        if 'error' in row:
            print(f"ID {row['id']:>3} | {row['error']}")
            continue
        print(f"ID {row['id']:>3} | pos {row['position']:5d} | torque {'ON ' if row['torque'] == 1 else 'OFF'}"
              f" | mode {row['mode']} | limits {row['min_angle']}-{row['max_angle']}"
              f" | {row['voltage']:.1f} V | {row['temperature']} C | load {row['load'] / 10:+.1f} %")
    if all('error' not in r for r in rows):
        print(f'Gripper count (0 open .. 255 closed): {g.positions_to_count([r["position"] for r in rows])}')
    return rows


def cmd_scan(g, gc, args):
    rows = print_scan(g)
    return 1 if any('error' in r for r in rows) else 0


def cmd_limits(g, gc, args):
    problems = g.limit_problems()
    if not problems:
        print('Angle limits allow the calibrated open/closed range on every servo.')
        return 0
    for servo_id, low, high, need_low, need_high in problems:
        print(f'ID {servo_id}: limits {low}-{high}, calibrated range needs {need_low}-{need_high}')
    if not args.fix:
        print('Run again with --fix to set those servos to the full range 0-4095 (EEPROM write).')
        return 1
    for servo_id, *_ in problems:
        if g.bus.read_u8(servo_id, REG_TORQUE_ENABLE):
            raise SystemExit(f'ID {servo_id} has torque ON; run with torque off (power-cycle or toggle q)')
        g.bus.write_eeprom_u16(servo_id, REG_MIN_ANGLE, 0)
        g.bus.write_eeprom_u16(servo_id, REG_MAX_ANGLE, 4095)
        print(f'ID {servo_id}: limits set to 0-4095')
    left = g.limit_problems()
    print('Limits fixed.' if not left else f'Still blocked: {left}')
    return 0 if not left else 1


def cmd_calibrate(g, gc, args):
    ask = args.ask
    ask('Torque goes OFF so the fingers can be moved by hand (nothing should be held). ENTER to continue: ')
    g.release_torque()
    ask('Move ALL fingers gently to FULLY OPEN (their hard stop), then press ENTER: ')
    opened = g.present_positions()
    ask('Move ALL fingers gently to FULLY CLOSED (fingertips just touching), then press ENTER: ')
    closed = g.present_positions()
    ids = g.config.ids
    for servo_id, o, c in zip(ids, opened, closed):
        print(f'ID {servo_id}: open {o}, closed {c}')
    backed = [o + (args.backoff if c > o else -args.backoff) for o, c in zip(opened, closed)]
    bad = [i for i, o, c in zip(ids, opened, closed) if abs(o - c) < 100]
    if bad:
        print(f'IDs {bad} barely moved: check the readings before using them.')
    wraps = [i for i, o, c in zip(ids, opened, closed) if abs(o - c) > 2048]
    if wraps:
        print(f'IDs {wraps} may have wrapped past 0/4095 on the way: re-centre them first '
              '(the midpoint calibration in lab21/lab22_gripper/aarac_chat.md).')
    print(f'\nPaste into the gripper: sts: section (open is backed off {args.backoff} counts from the stop):')
    print(f'    ids: [{", ".join(map(str, ids))}]')
    print(f'    open_positions: [{", ".join(map(str, backed))}]')
    print(f'    closed_positions: [{", ".join(map(str, closed))}]')
    return 0


def toggle_loop(g, gc, speed, read_key):
    """Enter = open/close (first press goes to the other end from where the fingers are now),
    q = torque OFF and quit. read_key() returns one byte (b'' = end of input)."""
    closed_now = g.get('POS') > (gc.open_count + gc.closed_count) / 2
    opening = closed_now
    print(f"Fingers are {'closed' if closed_now else 'open'}. "
          "ENTER = open/close | q = torque OFF and quit", flush=True)
    while True:
        key = read_key()
        if not key:
            print('Input ended: torque left ON.')
            return 0
        if key.lower() == b'q':
            g.release_torque()
            print('Torque OFF: the fingers are limp.', flush=True)
            return 0
        if key not in (b'\n', b'\r'):
            continue
        target = gc.open_count if opening else gc.closed_count
        t0 = time.monotonic()
        obj = g.move(target, speed, fast=True)
        state = {3: 'reached', 2: 'stalled closing (object?)', 1: 'stalled opening'}[obj]
        print(f"{'Open ' if opening else 'Close'} -> {state} in {time.monotonic() - t0:.2f} s, "
              f"positions {dict(zip(g.config.ids, g.state.last_positions))}", flush=True)
        opening = not opening


def cmd_toggle(g, gc, args):
    speed = percent_to_speed(args.speed)
    g.require_active()
    print(f'Speed {args.speed:g} %. Open = {dict(zip(g.config.ids, g.config.open_positions))}, '
          f'close = {dict(zip(g.config.ids, g.config.closed_positions))}')
    read_key = getattr(args, 'read_key', None)
    if read_key is not None:
        return toggle_loop(g, gc, speed, read_key)
    import termios
    import tty
    with open('/dev/tty', 'rb', buffering=0) as keyboard:
        saved = termios.tcgetattr(keyboard.fileno())
        try:
            tty.setcbreak(keyboard.fileno())          # single keys, no need to press ENTER after q
            return toggle_loop(g, gc, speed, lambda: keyboard.read(1))
        finally:
            termios.tcsetattr(keyboard.fileno(), termios.TCSANOW, saved)


def finish(g, gc, args):
    answer = args.ask('Release servo torque (fingers go limp; anything held DROPS)? [y/N]: ')
    if answer.strip().lower() == 'y':
        g.release_torque()
        print('Torque released.')
    else:
        print('Torque left ON: the fingers keep holding their position.')
    return 0


def grip_once(g, gc, args, report=None):
    g.open(gc)
    args.ask(f'Hold the {gc.ball_diameter_mm:g} mm ball centred between the open fingers, then press ENTER: ')
    accepted, width, reason = g.grip_ball(gc)
    contact = g.positions_to_count(g.state.last_positions)
    print(f'  {"ACCEPTED" if accepted else "REJECTED"}: {reason}')
    if g.state.obj == 2 and 0 < contact < 255:
        stroke = gc.ball_diameter_mm / (1 - contact / 255)
        print(f'  The fingers stopped at count {contact}. If that is the {gc.ball_diameter_mm:g} mm ball, '
              f'stroke_mm = {stroke:.1f} makes the width model match (now {gc.stroke_mm:g}).')
    if report is not None:
        report.check('ball grip accepted', accepted, f'{width:.1f} mm')
    if accepted:
        args.ask('Holding the ball. Keep a hand under it and press ENTER to open: ')
        g.open(gc)
    return accepted


def cmd_grip(g, gc, args):
    g.require_active()
    accepted = grip_once(g, gc, args)
    finish(g, gc, args)
    return 0 if accepted else 1


def release_trial(g, gc, start_count):
    """Close to start_count, fire the throw's release (one packet, no wait) and time the opening."""
    g.move(start_count, gc.speed)
    start = g.positions_to_count(g.state.last_positions)
    samples = []
    t0 = time.monotonic()
    g.open(gc, wait=False)
    while time.monotonic() - t0 < 1.0:
        count = g.get('POS')
        samples.append((time.monotonic() - t0, count))
        if count <= gc.open_count + 5:
            break

    def first(opened_counts):
        return next((t for t, c in samples if start - c >= opened_counts), float('nan'))

    per_mm = (gc.closed_count - gc.open_count) / gc.stroke_mm
    gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])] or [float('nan')]
    return {'poll_ms': 1000 * statistics.median(gaps), 'open_1mm': first(1 * per_mm),
            'open_3mm': first(3 * per_mm), 'fully_open': first(start - gc.open_count - 5)}


def print_latency(rows):
    print('  trial  poll   +1mm    +3mm   fully open   (ms after the release command)')
    for i, r in enumerate(rows, 1):
        print(f"  {i:4d}  {r['poll_ms']:4.1f}  " + '  '.join(
            f"{1000 * r[k]:6.0f}" for k in ('open_1mm', 'open_3mm', 'fully_open')))


def cmd_latency(g, gc, args):
    g.require_active()
    rows = [release_trial(g, gc, grip_target_count(gc)) for _ in range(args.trials)]
    print_latency(rows)
    print('Each reading can be one poll late. Put the "ball free" time (about +1..3 mm) in the throw '
          'config as opening_delay_seconds.')
    return finish(g, gc, args)


def cmd_verify(g, gc, args):
    report = Report()
    c = g.config
    print('\n1. Bus and servos (read only)')
    rows = print_scan(g)
    for row in rows:
        if 'error' in row:
            report.check(f"ID {row['id']} replies", False, row['error'])
            continue
        report.check(f"ID {row['id']} replies", True)
        report.check(f"ID {row['id']} position mode", row['mode'] == 0, f"mode {row['mode']}")
        report.check(f"ID {row['id']} supply voltage", row['voltage'] >= c.min_voltage, f"{row['voltage']:.1f} V")
        report.check(f"ID {row['id']} temperature", row['temperature'] < MAX_TEMPERATURE_C,
                     f"{row['temperature']} C")
    if any('error' in r for r in rows):
        print('Fix communication first: 12 V on, jumper on B, cable to every servo, right --port.')
        return report.summary()
    problems = g.limit_problems(rows)
    report.check('angle limits cover the calibrated range', not problems,
                 '; '.join(f'ID {p[0]} {p[1]}-{p[2]} needs {p[3]}-{p[4]}' for p in problems)
                 + (' -> run: limits --fix' if problems else ''))
    if problems:
        return report.summary()

    args.ask('\nThe fingers will MOVE next (empty gripper, hands clear, arm stopped). ENTER to continue: ')
    print('\n2. Torque on without a jump')
    before = tuple(r['position'] for r in rows)
    g.require_active()
    after = g.present_positions()
    drift = max(abs(a - b) for a, b in zip(before, after))
    report.check('torque on, fingers held where they were', drift <= c.reach_tolerance, f'moved {drift} counts')

    speed = percent_to_speed(args.speed)
    print(f'\n3. Empty open/close cycles at {args.speed:g} % speed')
    for cycle in range(1, args.cycles + 1):
        for name, target in (('open', gc.open_count), ('close to 90 %', EMPTY_CLOSE_COUNT)):
            t0 = time.monotonic()
            try:
                obj = g.move(target, speed)
            except GripperError as exc:
                report.check(f'cycle {cycle} {name}', False, str(exc))
                return report.summary()
            goals = g.count_to_positions(target)
            err = max(abs(p - q) for p, q in zip(g.state.last_positions, goals))
            report.check(f'cycle {cycle} {name}', obj == 3,
                         f'{"reached" if obj == 3 else "STALLED (finger blocked?)"} in '
                         f'{time.monotonic() - t0:.2f} s, worst finger {err} counts off')

    print('\n4. Empty grip is detected as "no object"')
    g.open(gc)
    accepted, width, reason = g.grip_ball(gc)
    report.check('empty grip rejected', not accepted, reason)

    print('\n5. Throw release path (one packet, nothing read back) at full speed')
    rows = [release_trial(g, gc, grip_target_count(gc)) for _ in range(args.trials)]
    print_latency(rows)
    report.check('release command opens the fingers', all(not math.isnan(r['fully_open']) for r in rows))

    if args.ball:
        print('\n6. Grip the real ball')
        grip_once(g, gc, args, report)
    else:
        print('\n6. Ball grip skipped (add --ball to test it)')
    g.open(gc)
    code = report.summary()
    finish(g, gc, args)
    return code


COMMANDS = {'verify': cmd_verify, 'scan': cmd_scan, 'limits': cmd_limits, 'calibrate': cmd_calibrate,
            'toggle': cmd_toggle, 'grip': cmd_grip, 'latency': cmd_latency}


def main(argv=None, ask=input):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=COMMANDS)
    ap.add_argument('--config', default=str(DEFAULT_CONFIG))
    ap.add_argument('--port', help='override gripper.sts.port')
    ap.add_argument('--sim', action='store_true', help='simulated servos, no hardware')
    ap.add_argument('--sim-ball', action='store_true', help='with --sim: a ball between the fingers')
    ap.add_argument('--speed', type=float, default=100.0, help='percent, for verify/toggle (default 100 = fastest)')
    ap.add_argument('--cycles', type=int, default=3, help='verify: empty open/close cycles')
    ap.add_argument('--trials', type=int, default=3, help='verify/latency: release trials')
    ap.add_argument('--ball', action='store_true', help='verify: also grip the real ball at the end')
    ap.add_argument('--fix', action='store_true', help='limits: rewrite blocking angle limits')
    ap.add_argument('--backoff', type=int, default=50, help='calibrate: counts to back off the open stop')
    args = ap.parse_args(argv)
    args.ask = ask
    gc = load_gripper_config(args.config, args.port)
    try:
        g = open_gripper(gc, args.sim, args.sim_ball or (args.sim and args.command == 'grip'))
    except GripperError as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    try:
        with g:
            return COMMANDS[args.command](g, gc, args)
    except GripperError as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    except (KeyboardInterrupt, EOFError):
        print('\nInterrupted. Torque is left as it was; run "scan" to check.', file=sys.stderr)
        return 130


if __name__ == '__main__':
    os.environ.setdefault('PYTHONDONTWRITEBYTECODE', '1')
    sys.exit(main())
