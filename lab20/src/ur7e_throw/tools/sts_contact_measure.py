#!/usr/bin/env python3
"""Measure where the STS fingers touch the ball and print the stroke_mm that makes the width model match.

Closes slowly toward FULLY closed at the grip torque limit while you hold the ball, so the fingers
stall on the ball wherever it really is (sts_gripper_check.py grip stops at the grip target and
cannot see a contact beyond it). The arm never moves.

  python3 tools/sts_contact_measure.py --config config/range_v6_sts/throw_range_1p30m.yaml
  ... --sim       rehearse on simulated servos
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ur7e_throw.grip import GripperConfig, width_to_count  # noqa: E402
from ur7e_throw.sts_gripper import StsGripper, load_gripper_section  # noqa: E402


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', type=Path, required=True, help='config with a type: sts3215 gripper: section')
    p.add_argument('--speed', type=int, default=48, help='closing speed 0..255 (default 48, slow)')
    p.add_argument('--sim', action='store_true', help='simulated servos with a ball at the current model width')
    args = p.parse_args(argv)
    gc = load_gripper_section(args.config)
    if gc.type != 'sts3215':
        p.error(f'{args.config} has gripper type {gc.type}, not sts3215')
    if args.sim:
        from ur7e_throw.sts_sim import make_sim_gripper
        g = make_sim_gripper(gc, ball=True)
    else:
        g = StsGripper.from_gripper_config(gc)
    with g:
        g.require_active()
        g.open(gc)
        input(f'Hold the {gc.ball_diameter_mm:g} mm ball where it sits in the throw, centred between the '
              'open fingers. Press ENTER to close slowly onto it (Ctrl+C to cancel): ')
        result = g.move(gc.closed_count, args.speed, fast=False)
        contact = g.positions_to_count(g.state.last_positions)
        print(f'Stopped at count {contact} (0 open .. {gc.closed_count} closed), servo positions '
              f'{dict(zip(g.config.ids, g.state.last_positions))}')
        # Load (0.1 % of max torque) tells pressing on the ball from resting on air: a finger that
        # stops within reach_tolerance of the closed goal counts as "reached" even if the ball stopped it.
        loads = {r['id']: abs(r.get('load', 0)) / 10 for r in g.read_status()}
        limit = g.config.grip_torque_limit / 10
        print('Load while closed: ' + ', '.join(f'ID {i} {v:.1f} %' for i, v in loads.items())
              + f'   (grip torque limit {limit:g} %; pressing on the ball reads near it, air reads a few %)')
        pressing = sum(v >= 0.3 * limit for v in loads.values())
        if result != 2 and pressing < 2:
            print('The fingers did NOT stall and are not pressing: they closed fully without meeting the '
                  'ball. Was it centred between the fingertips?')
        elif result != 2:
            print(f'\nThe ball stops the fingers AT the calibrated closed position ({pressing} of 3 pressing): '
                  'the closed calibration already is the ball. There is no room to squeeze past it, so '
                  'the closed positions must move further in (see the note printed by the assistant).')
        else:
            span = gc.closed_count - gc.open_count
            stroke = gc.ball_diameter_mm / (1 - (contact - gc.open_count) / span)
            print(f'\n  stroke_mm: {stroke:.1f}      (now {gc.stroke_mm:g}; the model put the ball at count '
                  f'{width_to_count(gc.ball_diameter_mm, gc)})')
            print(f'Put that in the gripper: section of {args.config}.')
        input('Keep a hand under the ball and press ENTER to open the fingers: ')
        g.open(gc)
    return 0


if __name__ == '__main__':
    sys.exit(main())
