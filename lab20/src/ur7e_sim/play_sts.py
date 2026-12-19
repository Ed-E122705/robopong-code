"""Play a throw config with the custom STS3215 gripper (sts_gripper_model.py) holding the ball.

The arm follows the config's swing. At the config's open command the three fingers swing open with
the servo's speed and acceleration, and the ball leaves when it stops touching them.

  python3 src/ur7e_sim/play_sts.py --config src/ur7e_throw/config/range_v6_sts/throw_range_1p30m.yaml
  python3 src/ur7e_sim/play_sts.py --config src/ur7e_throw/config/Nov24_sts/throw_range_v6_0p8_to_1p7m.yaml --range 1.5
  --view           MuJoCo window (use mjpython on macOS); --slow 5 for slow motion
  --snapshot F.png picture of the gripper holding the ball (needs pillow)
"""
import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import play_fitted as pf  # noqa: E402
import sts_gripper_model as sts  # noqa: E402

STEPS_PER_REV = 4096
HANDE_OPEN_M = 0.025
LOST_M = 0.02  # ball this far from the cage centre has left the cage


def finger_profile(settings):
    """Open angle per finger (rad), top speed and acceleration of the release, from the gripper: block."""
    servo = settings['gripper']['sts']
    rad = 2 * math.pi / STEPS_PER_REV
    angles = np.abs(np.subtract(servo['open_positions'], servo['closed_positions'])) * rad
    speed = servo['release_speed'] * rad
    acceleration = servo['acceleration'] * 100 * rad  # register unit: 100 steps/s^2
    return angles, speed, acceleration


def ramp(t, angle, speed, acceleration):
    """Trapezoid-profile angle t seconds after the move starts (no braking: the ball is long gone)."""
    if t <= 0:
        return np.zeros_like(angle)
    t_up = speed / acceleration
    travel = 0.5 * acceleration * t * t if t < t_up else 0.5 * speed * t_up + speed * (t - t_up)
    return np.minimum(travel, angle)


def play(config, range_m=None, ball_m=sts.BALL_M, mount_m=0.9, latency_s=0.005, delay_s=None,
         flip=False, view=False, slow=1.0, snapshot=None):
    plan, settings, _, _ = pf.load_plan(config, range_m=range_m)
    if (settings.get('gripper') or {}).get('type') != 'sts3215':
        raise SystemExit(f'{config} does not use the STS gripper (pick a config from range_v6_sts/ or Nov24_sts/)')
    model, data = sts.load_scene(ball_m, mount_m, flip)
    ids = pf._ids(model)
    ball, cage = ids['ball_body'], model.site('sts_cage').id
    servos = [model.actuator(f'sts_servo{i}').id for i in range(3)]
    touch = {model.geom(i).id for i in range(model.ngeom) if model.geom(i).name.startswith('sts_')}
    angles, speed, acceleration = finger_profile(settings)
    release = float(plan.release_time)
    open_at = float(getattr(plan, 'command_time', release - settings['opening_delay_seconds']))
    if delay_s is not None:
        open_at = release - delay_s
    move_at = open_at + latency_s

    q0 = plan.state(0.0)[0]
    data.qpos[ids['arm_q']] = q0
    for side in ('left', 'right'):  # Hand-E jaws parked out of the way (their fingers are off)
        qadr, ctrl = ids['jaws'][side]
        data.qpos[qadr] = data.ctrl[ctrl] = HANDE_OPEN_M
    mujoco.mj_forward(model, data)
    data.qpos[ids['ball_q']:ids['ball_q'] + 3] = data.site_xpos[cage]
    mujoco.mj_forward(model, data)
    mass = np.zeros((model.nv, model.nv))

    def offset():
        return float(np.linalg.norm(data.xpos[ball] - data.site_xpos[cage]))

    def touching():
        return any(ids['pads']['ball'] in (c.geom1, c.geom2) and touch & {c.geom1, c.geom2}
                   for c in data.contact[:data.ncon])

    for _ in range(int(0.5 / model.opt.timestep)):  # let the ball settle in the cage
        mujoco.mj_fullM(model, data, mass)
        pf.step_hold(model, data, ids, q0, mass)
    settled = offset()
    if snapshot:
        _snapshot(model, data, cage, snapshot)

    viewer = mujoco.viewer.launch_passive(model, data) if view else None
    if viewer:
        pf._frame(viewer, settings.get('camera'))
    start, wall = data.time, time.perf_counter()
    play_offset = settled
    last_contact = None  # (time, position, velocity) at the latest touch after the fingers started
    landing = None
    for step in range(int((plan.duration + 4.0) / model.opt.timestep)):
        t = step * model.opt.timestep
        if t <= plan.duration:
            q_des, qd_des, qdd_des = plan.state(t)
        else:
            q_des, qd_des, qdd_des = plan.state(plan.duration)[0], np.zeros(6), np.zeros(6)
        data.ctrl[servos] = ramp(t - move_at, angles, speed, acceleration)
        mujoco.mj_fullM(model, data, mass)
        data.ctrl[ids['arm_ctrl']] = pf.arm_torque(model, data, ids, q_des, qd_des, mass, qdd_des)
        velocity, _, _ = pf.apply_air(model, data, ids)
        mujoco.mj_step(model, data)
        if t < move_at:
            play_offset = max(play_offset, offset())
        if touching() or t < move_at:
            last_contact = (t, data.xpos[ball].copy(), pf.body_velocity(model, data, ball)[1])
        if data.xpos[ball][2] <= 0.0205 and pf.body_velocity(model, data, ball)[1][2] < 0:
            landing = data.xpos[ball].copy()
            break
        if viewer and step % 8 == 0:
            if not viewer.is_running():
                break
            ahead = (data.time - start) * slow - (time.perf_counter() - wall)
            if ahead > 0:
                time.sleep(ahead)
            viewer.sync()
    if viewer:
        print('Throw finished. Close the MuJoCo window to exit.')
        while viewer.is_running():
            viewer.sync()
            time.sleep(0.05)
        viewer.close()
    t_leave, position, v = last_contact
    return {
        'held': play_offset < LOST_M,
        'settled_mm': settled * 1000,
        'max_offset_mm': play_offset * 1000,
        'leaves_ms': (t_leave - release) * 1000,
        'release_position_m': position,
        'speed_m_s': float(np.linalg.norm(v)),
        'elevation_deg': math.degrees(math.atan2(v[2], math.hypot(v[0], v[1]))),
        'landing_m': landing,
        'distance_m': None if landing is None else math.hypot(landing[0], landing[1]),
        'side_m': None if landing is None else float(landing[1]),
    }


def _snapshot(model, data, cage, path):
    from PIL import Image
    renderer = mujoco.Renderer(model, 720, 640)
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0  # hide collision shapes
    frames = []
    for lookat_up, distance, azimuth, elevation in ((0.07, 0.75, 90, 0), (0.02, 0.45, 35, -20)):
        camera = mujoco.MjvCamera()
        camera.lookat[:] = data.site_xpos[cage] + [0, 0, lookat_up]
        camera.distance, camera.azimuth, camera.elevation = distance, azimuth, elevation
        renderer.update_scene(data, camera=camera, scene_option=option)
        frames.append(renderer.render().copy())
    Image.fromarray(np.hstack(frames)).save(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', type=Path, required=True)
    ap.add_argument('--range', type=float, dest='range_m')
    ap.add_argument('--ball', type=float, default=sts.BALL_M, help='flange to ball centre, m')
    ap.add_argument('--mount', type=float, default=0.9, help='base height above the floor, m')
    ap.add_argument('--latency', type=float, default=0.005, help='command to servo motion, s (not measured)')
    ap.add_argument('--delay', type=float, help="override the config's opening_delay_seconds")
    ap.add_argument('--flip', action='store_true', help='bracket mounted the other way round (180 deg)')
    ap.add_argument('--view', action='store_true')
    ap.add_argument('--slow', type=float, default=1.0)
    ap.add_argument('--snapshot', type=Path)
    args = ap.parse_args()
    r = play(args.config, args.range_m, args.ball, args.mount, args.latency, args.delay, args.flip,
             args.view, args.slow, args.snapshot)
    print(f"ball {args.ball:.4f} m from flange, base {args.mount} m up")
    print(f"in the cage until the fingers move: {'yes' if r['held'] else 'NO'} "
          f"(moves {r['max_offset_mm']:.1f} mm from the cage centre)")
    print(f"leaves {r['leaves_ms']:+.0f} ms from the planned instant, "
          f"{r['speed_m_s']:.2f} m/s at {r['elevation_deg']:.1f} deg")
    if r['landing_m'] is not None:
        print(f"lands {r['distance_m']:.3f} m from the base axis, y {r['side_m']:+.3f} m")


if __name__ == '__main__':
    main()
