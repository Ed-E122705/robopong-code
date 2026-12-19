"""Aim a throw_ranges config at a target point: which --range and --base-angle hit it. No ROS imports.

The target is a point in base_link (x forward, y left, z up, metres): for example the
/throw_target/pose that lab21's aruco_throw_alignment publishes. The ball should come down
through it.

For each table row the ball leaves the jaws with a known position and velocity (the planner's
20 cm ball point, at base angle 0). It is flown with the same quadratic drag as the MuJoCo sim
(ur7e_sim/ball_aero.py) down to the target's height. That fast model is then corrected by the
row's measured contact-sim landing (sim_landing_m, sim_heading_deg at the sim floor), which
carries what the fast model leaves out: where the Hand-E really lets go of the ball, and the
spin. The range is solved so the corrected landing distance at the target height equals the
target's distance from the base axis, and the base angle so the landing direction points at it.
Turning the whole throw about the base axis (base_angle) does not change the distance.
"""
import math

import numpy as np

from .fitted_trajectory import ConfigError, forward
from .whip import load_whip

# Copied from ur7e_sim/ball_aero.py (test_aim checks they still agree).
RADIUS_M = 0.02
MASS_KG = 0.0027
AIR_DENSITY = 1.225
DRAG_COEFFICIENT = 0.47
DRAG_PER_MASS = 0.5 * AIR_DENSITY * math.pi * RADIUS_M ** 2 * DRAG_COEFFICIENT / MASS_KG
GRAVITY = 9.81
# The contact sim's floor, in base_link: robot_mount at 0.9 m, landing when the ball centre is
# 0.02 m above the floor (ur7e_sim/hande_model.py and play_fitted.py).
SIM_FLOOR_Z = 0.02 - 0.9


def release_state(plan):
    """Ball centre position and velocity (base_link) when the jaws let go, planner's 20 cm ball point."""
    q, _, _ = plan.state(plan.release_time)
    return forward(q, plan.tcp)[0], plan.ball_velocity(plan.release_time)


def fly_to_height(position, velocity, z, dt=0.0005):
    """Drag flight until the ball comes down through height z. Returns (x, y) there, or None."""
    p, v = np.array(position, dtype=float), np.array(velocity, dtype=float)
    for _ in range(int(10.0 / dt)):
        speed = float(np.linalg.norm(v))
        a = -DRAG_PER_MASS * speed * v - np.array([0.0, 0.0, GRAVITY])
        p_next, v_next = p + v * dt + 0.5 * a * dt * dt, v + a * dt
        if v_next[2] < 0 and p_next[2] <= z <= p[2]:
            f = (p[2] - z) / max(p[2] - p_next[2], 1e-12)
            return p[:2] + f * (p_next[:2] - p[:2])
        p, v = p_next, v_next
        if p[2] < z and v[2] < 0:
            return None  # released below the target height, already falling
    return None


def _rows(config_path):
    import yaml
    raw = yaml.safe_load(open(config_path))
    table = (raw.get('throw_ranges') or {}).get('table') if isinstance(raw, dict) else None
    if not table:
        raise ConfigError('Aiming needs a config with a throw_ranges: table')
    missing = [r['range_m'] for r in table if 'sim_landing_m' not in r or 'sim_heading_deg' not in r]
    if missing:
        raise ConfigError('Every throw_ranges row needs sim_landing_m and sim_heading_deg to aim with '
                          f'(missing for {missing}); regenerate with make_range_family.py --single')
    return sorted(table, key=lambda r: r['range_m'])


_RELEASES = {}


def _releases(config_path):
    """Each row's release state, cached per file version (loading a row solves its swing, ~1 s)."""
    import os
    key = (os.path.abspath(config_path), os.path.getmtime(config_path))
    if key not in _RELEASES:
        _RELEASES[key] = [(row, *release_state(load_whip(config_path, row['range_m'], 0.0)[0]))
                          for row in _rows(config_path)]
    return _RELEASES[key]


def landing_table(config_path, target_z):
    """[(range_m, landing distance, landing heading deg)] at height target_z, sim-corrected, base angle 0."""
    out = []
    for row, p, v in _releases(config_path):
        floor = fly_to_height(p, v, SIM_FLOOR_Z)
        here = fly_to_height(p, v, target_z)
        if floor is None or here is None:
            out.append((row['range_m'], None, None))
            continue
        dist_fix = row['sim_landing_m'] - math.hypot(*floor)
        head_fix = row['sim_heading_deg'] - math.degrees(math.atan2(floor[1], floor[0]))
        out.append((row['range_m'], math.hypot(*here) + dist_fix,
                    math.degrees(math.atan2(here[1], here[0])) + head_fix))
    return out


def aim(config_path, target):
    """(range_m, base_angle_deg, info) that land the ball on target = (x, y, z) in base_link."""
    x, y, z = (float(c) for c in target)
    if not all(math.isfinite(c) for c in (x, y, z)):
        raise ConfigError('The target position must be finite')
    want = math.hypot(x, y)
    rows = [r for r in landing_table(config_path, z) if r[1] is not None]
    if len(rows) < 2:
        raise ConfigError(f'No throw in this config comes down through z {z:+.2f} m (too high)')
    ranges, dists, heads = (np.array(c) for c in zip(*rows))
    if np.any(np.diff(dists) <= 0):
        raise ConfigError('Landing distance does not grow with range at this height; cannot aim')
    if not dists[0] - 1e-9 <= want <= dists[-1] + 1e-9:
        raise ConfigError(f'Target {want:.2f} m from the base axis is out of reach at height z {z:+.2f} m: '
                          f'this config lands {dists[0]:.2f}-{dists[-1]:.2f} m there')
    range_m = float(np.interp(want, dists, ranges))
    heading = float(np.interp(want, dists, heads))
    bearing = math.degrees(math.atan2(y, x))
    base_angle = (bearing - heading + 180.0) % 360.0 - 180.0
    return round(range_m, 4), round(base_angle, 2), {
        'target_m': [x, y, z], 'target_distance_m': want, 'target_bearing_deg': bearing,
        'landing_heading_at_base_0_deg': heading, 'table_at_height': rows}
