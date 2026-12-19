#!/usr/bin/env python3
"""Make custom-gripper (STS3215) copies of the v6 throw configs. The swing is untouched.

The gripper: block and opening_delay_seconds come from the TEMPLATE (tune the gripper there), and
replace the Hand-E ones in every source config:

  config/range_v6/throw_range_*.yaml           -> config/range_v6_sts/
  config/Nov24/throw_range_v6_0p8_to_1p7m.yaml -> config/Nov24_sts/   (pick_throw / aruco_throw table)

Rerun after editing the template or regenerating the range family:
  python3 tools/make_sts_configs.py            (from src/ur7e_throw)
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'config'
TEMPLATE = CONFIG / 'range_v6_sts' / 'throw_range_1p30m.yaml'
JOBS = [(sorted((CONFIG / 'range_v6').glob('throw_range_*.yaml')), CONFIG / 'range_v6_sts'),
        ([CONFIG / 'Nov24' / 'throw_range_v6_0p8_to_1p7m.yaml'], CONFIG / 'Nov24_sts')]
MARK = '# STS3215 (custom three-finger) gripper variant'
GRIPPER = re.compile(r'^gripper:.*?(?=^robot_limits:)', re.S | re.M)
DELAY = re.compile(r'^opening_delay_seconds:.*\n(?:^ +#.*\n)*', re.M)


def template_parts():
    text = TEMPLATE.read_text()
    return GRIPPER.search(text).group(0), DELAY.search(text).group(0)


def convert(source, out_dir, gripper, delay):
    text = source.read_text()
    if MARK in text:
        raise SystemExit(f'{source} is already an STS variant')
    for pattern, what in ((GRIPPER, 'gripper: block'), (DELAY, 'opening_delay_seconds')):
        if len(pattern.findall(text)) != 1:
            raise SystemExit(f'{source}: expected exactly one {what}')
    rel = source.relative_to(CONFIG)
    new_rel = Path(out_dir.name) / source.name
    text = GRIPPER.sub(lambda _: gripper, text)
    text = DELAY.sub(lambda _: delay, text)
    text = text.replace(f'config/{rel}', f'config/{new_rel}')
    header = (f'{MARK} of {rel}, made by tools/make_sts_configs.py.\n'
              f'# Same swing; only gripper: and opening_delay_seconds come from {TEMPLATE.relative_to(CONFIG)}.\n'
              f'# Hand-E: use {rel}. Edit the template and rerun the tool, not this file.\n'
              '# Run with --execute --no-ball and put the ball in at the "Jaws must be EMPTY" prompt (cage grip).\n'
              '# Stop sts_gripper_node first: the throw opens the gripper port itself.\n')
    out = out_dir / source.name
    out.write_text(header + text)
    return out


def main():
    gripper, delay = template_parts()
    template_text = TEMPLATE.read_text()
    written = []
    for sources, out_dir in JOBS:
        out_dir.mkdir(exist_ok=True)
        for source in sources:
            written.append(convert(source, out_dir, gripper, delay))
    # The template itself was just rewritten from its Hand-E source; its gripper part must be unchanged.
    assert template_parts() == (GRIPPER.search(template_text).group(0), DELAY.search(template_text).group(0))
    for path in written:
        print(path.relative_to(ROOT))
    return 0


if __name__ == '__main__':
    sys.exit(main())
