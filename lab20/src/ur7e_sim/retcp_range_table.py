"""Re-solve a throw_ranges: table for a new flange-to-ball distance (tcp_offset_m), keeping the file's comments.

Same swing, gripper and options; only tcp_offset_m and the table rows change. Each row's speed_fraction is
solved (make_range_family.solve) so the MuJoCo contact sim lands on range_m again; reach runs linearly
from --reach-min to --reach-max. Every row runs in its own process (long single runs got killed).

  python3 src/ur7e_sim/retcp_range_table.py --tcp 0.27 --reach-max 0.90 \\
      src/ur7e_throw/config/Nov24_sts/throw_range_v6_0p8_to_1p7m.yaml \\
      src/ur7e_throw/config/Nov24_sts_tcp27/throw_range_v6_0p8_to_1p7m.yaml
"""
import argparse
import copy
import datetime
import json
import math
import re
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))


def base_of(src, tcp):
    raw = yaml.safe_load(Path(src).read_text())
    targets = [r['range_m'] for r in raw['throw_ranges']['table']]
    base = copy.deepcopy(raw)
    base.pop('throw_ranges')
    base.pop('base_angle_deg', None)
    base['tcp_offset_m'] = tcp
    return base, targets


def solve_row(args):
    import make_range_family as mf
    import playground as pg
    pg.SCENE = pg.Scene()
    base, targets = base_of(args.src, args.tcp)
    t = args.row
    reach = args.reach_min + (t - targets[0]) / (targets[-1] - targets[0]) * (args.reach_max - args.reach_min)
    f, sim = mf.solve(base, reach, t, log=False)
    _, check = mf.estimate(base, reach, f)
    print(json.dumps({
        'row': {'range_m': t, 'reach_m': round(reach, 4), 'speed_fraction': round(f, 4),
                'sim_landing_m': round(sim['distance_m'], 3),
                'sim_heading_deg': round(math.degrees(math.atan2(sim['landing_m'][1], sim['landing_m'][0])), 2)},
        'info': {'held': bool(sim['held_until_open']), 'torque_pct': round(max(sim['torque_fraction']) * 100),
                 'checks': 'ok' if check['ok'] else check['errors'],
                 'jaw_m_s': round(check['jaw_release']['speed_m_s'], 3),
                 'jaw_deg': round(check['jaw_release']['elevation_deg'], 1),
                 'rest_radii_cm': [round(p['radius_m'] * 100, 1) for p in check['rest_poses']]}}))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('src', type=Path)
    ap.add_argument('out', type=Path, nargs='?')
    ap.add_argument('--tcp', type=float, required=True, help='new tcp_offset_m (flange to ball centre, m)')
    ap.add_argument('--reach-min', type=float, default=0.60)
    ap.add_argument('--reach-max', type=float, default=0.882)
    ap.add_argument('--row', type=float, help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.row is not None:
        return solve_row(args)
    text = args.src.read_text()
    _, targets = base_of(args.src, args.tcp)
    old_tcp = yaml.safe_load(text)['tcp_offset_m']
    rows = []
    print(f'{len(targets)} rows, tcp {old_tcp} -> {args.tcp} m, reach {args.reach_min}-{args.reach_max} m', flush=True)
    for t in targets:
        cmd = [sys.executable, __file__, str(args.src), '--tcp', str(args.tcp), '--reach-min', str(args.reach_min),
               '--reach-max', str(args.reach_max), '--row', str(t)]
        done = subprocess.run(cmd, capture_output=True, text=True)
        line = next((l for l in reversed(done.stdout.splitlines()) if l.startswith('{')), None)
        if done.returncode or line is None:
            sys.exit(f'row {t} failed (exit {done.returncode}):\n{done.stderr[-2000:]}')
        r = json.loads(line)
        rows.append(r['row'])
        print(f"  {t:.2f} m: reach {r['row']['reach_m']:.4f} fraction {r['row']['speed_fraction']:.4f} "
              f"sim {r['row']['sim_landing_m']:.3f} m | {r['info']}", flush=True)
    if args.out is None:
        return 0
    old_line = re.search(r'^tcp_offset_m:[^\n]*\n', text, re.M)
    text = text.replace(old_line.group(0), f'tcp_offset_m: {args.tcp}   # flange -> ball centre (was {old_tcp})\n')
    table = yaml.safe_dump({'table': rows}, sort_keys=False, default_flow_style=None)
    table = ''.join('  ' + l + '\n' for l in table.splitlines())
    text, n = re.subn(r'(throw_ranges:\n  default_m: [^\n]*\n)  table:\n(?:  - [^\n]*\n)+',
                      lambda m: m.group(1) + table, text)
    if n != 1:
        sys.exit('could not find the throw_ranges table to replace')
    src_rel = '/'.join(args.src.resolve().parts[-2:])
    out_rel = '/'.join(args.out.resolve().parts[-2:])
    text = text.replace(f'config/{src_rel}', f'config/{out_rel}')
    head = (f'# tcp_offset_m revision ({datetime.date.today().isoformat()}) of {src_rel}: ball held {args.tcp} m from the\n'
            f'# flange (was {old_tcp}). Same swing and gripper; the throw_ranges table was re-solved by\n'
            f'# ur7e_sim/retcp_range_table.py (reach {args.reach_min}-{args.reach_max} m) so the MuJoCo contact sim lands\n'
            '# on each range_m again. Re-teach the pick pose (Nov24/ball_pick.yaml) for the new jaw length.\n')
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(head + text)
    print(f'wrote {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
