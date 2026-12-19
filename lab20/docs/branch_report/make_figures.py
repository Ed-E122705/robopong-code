"""Figures for the throwbot branch report. Uses the repo's own solver (no MuJoCo needed)."""
import csv, json, math, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

REPO = Path('/Users/vedantagrawal/UCB/Academics/Code/Fall/FinalProject/lab20')
PKG = REPO / 'src/ur7e_throw'
sys.path.insert(0, str(PKG))
from ur7e_throw.whip import load_whip  # noqa
from ur7e_throw.robot_limits import playback, LimitedPlayback, tool_point_velocity  # noqa
from ur7e_throw.fitted_trajectory import FittedTrajectory, forward, JOINT_NAMES  # noqa
from ur7e_throw import aim  # noqa

OUT = Path(sys.argv[1])
OUT.mkdir(parents=True, exist_ok=True)
FAMILY = PKG / 'config/Nov24/throw_range_v6_0p8_to_1p7m.yaml'
V4 = PKG / 'config/Nov21/throw_2p5m_release_params_v4.yaml'
V6 = PKG / 'config/Nov21/throw_within_cap_v6_elev32.yaml'

# palette (reference instance, light mode)
S = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
TXT, TXT2, GRID = '#191919', '#666666', '#e6e6e6'
SEQ = LinearSegmentedColormap.from_list('seq', ['#84b9f3', '#519ced', '#2370cd', '#1757ac', '#0e3d7e'])
CAP = '#ec4647'
plt.rcParams.update({
    'font.size': 12, 'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': TXT, 'xtick.color': TXT2,
    'ytick.color': TXT2, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
    'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2,
    'axes.titleweight': 'bold', 'axes.titlesize': 13, 'axes.titlelocation': 'left',
    'figure.dpi': 110, 'savefig.dpi': 200, 'legend.frameon': False,
})
JL = {0: 'shoulder_pan', 1: 'shoulder_lift', 2: 'elbow', 3: 'wrist_1', 4: 'wrist_2', 5: 'wrist_3'}
summary = {}


def save(fig, name):
    fig.savefig(OUT / name, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print('wrote', name, flush=True)


# ---------------------------------------------------------------- 1. timeline
events = [
    ('2026-11-11', 'Taught poses', 'lab20: 3 freedrive poses, cubic dry_throw'),
    ('2026-11-17', 'Video fit', 'V4 TossingBot fit: 24 knots, C2 quintics'),
    ('2026-11-17', 'Safe route', 'Candle transit from tuck + clearance checks'),
    ('2026-11-17', 'Gripper', 'Hand-E over URCap socket, release trigger'),
    ('2026-11-17', 'Retime', 'Fastest smooth timing (2.9 rad/s, 14 rad/s²)'),
    ('2026-11-19', 'Whip swing', 'Generated swing, 2.5 m target (Lakshya)'),
    ('2026-11-19', 'Speed split', '--speed vs --transit-speed'),
    ('2026-11-21', 'Release params', 'v4: release point/speed/angle → IK'),
    ('2026-11-21', 'Robot telemetry', 'Flange capped at 1.35 m/s, scaling → 0.30'),
    ('2026-11-21', 'Within cap', 'v6: search under cap → 1.70 m'),
    ('2026-11-24', 'Range family', '10 configs, 0.8–1.7 m (range_v6)'),
    ('2026-11-24', 'Single file', 'throw_ranges table + --range'),
    ('2026-11-24', 'Pick + base angle', 'Ball pick route, --base-angle'),
    ('2026-11-25', 'ArUco aiming', 'Tag pose → (range, base angle)'),
]
import datetime as dt
fig, ax = plt.subplots(figsize=(12, 7.2))
n = len(events)
prev = None
for i, (date, title, desc) in enumerate(events):
    yy = n - 1 - i
    d = dt.date.fromisoformat(date)
    if d != prev:
        ax.text(-0.15, yy, d.strftime('%b %d'), ha='right', va='center', fontsize=11, color=TXT, weight='bold')
        if prev is not None:
            ax.axhline(yy + 0.5, color=GRID, lw=1)
    prev = d
    ax.scatter([0], [yy], s=60, color=S[0], edgecolor='white', linewidth=2, zorder=3)
    ax.text(0.15, yy, title, va='center', fontsize=11, color=TXT, weight='bold')
    ax.text(2.2, yy, desc, va='center', fontsize=10.5, color=TXT2)
ax.plot([0, 0], [0, n - 1], color='#bbbbbb', lw=1.2, zorder=1)
ax.set_xlim(-1.3, 8.5); ax.set_ylim(-0.7, n - 0.3)
ax.axis('off')
ax.set_title('How the throw trajectory evolved on vedant-throwbot-gpt-v2 (Nov 11 – Nov 25)')
save(fig, 'fig01_timeline.png')

# ---------------------------------------------------------------- 2. V4 video-fitted trajectory
ft = FittedTrajectory(PKG / 'data/tossingbot_v4.json', 13.8)
ts = np.linspace(0, ft.duration, 1200)
Q = np.array([ft.state(t)[0] for t in ts])
QD = np.array([ft.state(t)[1] for t in ts])
fig, axs = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
for k, j in enumerate([1, 2, 3]):
    axs[0].plot(ts, np.degrees(Q[:, j]), color=S[k], label=JL[j])
    axs[0].scatter(np.arange(24) * ft.dt, np.degrees(ft.q[:, j]), s=14, color=S[k], zorder=3,
                   edgecolor='white', linewidth=1)
    axs[1].plot(ts, QD[:, j], color=S[k], label=JL[j])
for a in axs:
    a.axvline(ft.release_time, color=TXT2, ls='--', lw=1)
    for lo, hi, lab in [(0, 8, 'lift / fold'), (8, 13.5, 'unfold'), (14, 18, 'follow-through'), (18, 23, 'return')]:
        pass
axs[0].text(ft.release_time + 0.1, axs[0].get_ylim()[1] * 0.95, 'nominal release\n(phase 13.5)', fontsize=9,
            color=TXT2, va='top')
for lo, hi, lab in [(0, 8, 'lift / fold'), (8, 13.5, 'unfold'), (14, 18, 'follow-through'), (18, 23, 'return')]:
    axs[1].text((lo + hi) / 2 * ft.dt, -0.6, lab, ha='center', fontsize=9, color=TXT2)
axs[0].set_ylabel('joint angle (deg)')
axs[1].set_ylabel('joint speed (rad/s)')
axs[1].set_ylim(-0.66, 0.4)
axs[1].set_xlabel('time (s), default T = 13.8 s')
axs[0].legend(loc='lower right', ncol=3, bbox_to_anchor=(1, 1.0))
axs[0].set_title('Stage 1 · V4 TossingBot video fit: 24 knots (dots), C² quintics', pad=28)
save(fig, 'fig02_v4_video_fit.png')
summary['v4_fit'] = {'duration': ft.duration, 'release_time': ft.release_time,
                     'peak_speed': float(np.abs(QD).max())}

# ---------------------------------------------------------------- 3. whip anatomy (1.2 m)
plan, settings = load_whip(FAMILY, 1.2)
ts = np.linspace(0, plan.duration, 800)
rate = np.array([plan._sigma(t)[1] for t in ts])
QD = np.array([plan.state(t)[1] for t in ts])
fig, axs = plt.subplots(2, 1, figsize=(12, 7), sharex=True, gridspec_kw={'height_ratios': [1, 1.6]})
axs[0].plot(ts, rate, color=S[0])
a, cb, ca, d = plan.accel_time, plan.coast_before, plan.coast_after, plan.decel_time
for x0, x1, lab in [(0, a, f'half-cosine speed-up\n{a:.3f} s'), (a, a + cb + ca, 'coast'),
                    (a + cb + ca, plan.duration, f'half-cosine slow-down\n{d:.3f} s')]:
    axs[0].axvspan(x0, x1, color=['#f4f8fe', '#e8f1fc', '#f4f8fe'][[0, 1, 2][int(x0 > 0) + int(x0 > a + 1e-9)]], lw=0)
axs[0].text(0.13, 0.78, f'half-cosine speed-up\n{a:.3f} s', ha='center', fontsize=9.5, color=TXT2)
axs[0].text(0.76, 0.78, f'half-cosine slow-down\n{d:.3f} s', ha='center', fontsize=9.5, color=TXT2)
axs[0].text(a + 0.5*(cb+ca), 0.86, 'coast', ha='center', fontsize=9, color=TXT2)
axs[0].set_ylabel('ṡ(t)  (fraction of\nrelease joint speed)')
axs[0].set_ylim(-0.05, 1.12)
for k, j in enumerate([0, 1, 2, 3]):
    axs[1].plot(ts, QD[:, j], color=S[k], label=JL[j])
for ax_ in axs:
    ax_.axvline(plan.command_time, color=TXT2, ls=':', lw=1.3)
    ax_.axvline(plan.release_time, color=TXT, ls='--', lw=1.3)
axs[0].text(plan.command_time - 0.008, 0.12, f'jaw open command\n{plan.command_time:.3f} s', ha='right', fontsize=9, color=TXT2)
axs[0].text(plan.release_time + 0.008, 0.12, f'ball free {plan.release_time:.3f} s\n(+34 ms Hand-E delay)', fontsize=9, color=TXT)
axs[1].set_ylabel('joint speed (rad/s)')
axs[1].set_xlabel('time (s)')
axs[1].legend(loc='lower right', ncol=2)
axs[0].set_title('Stage 3 · The generated "whip" swing (1.20 m throw): q(t) = q_rel + s(t)·q̇_rel')
save(fig, 'fig03_whip_anatomy.png')
summary['whip_1p2'] = {'accel': a, 'coast_before': cb, 'coast_after': ca, 'decel': d, 'duration': plan.duration,
                       'release': plan.release_time, 'command': plan.command_time,
                       'q_release': plan.q_release.tolist(), 'qd_release': plan.qd_release.tolist()}

# ---------------------------------------------------------------- 4. real robot: tool speed cap
rows = list(csv.reader(open(PKG / 'data/run1.csv')))
js = np.array([[float(v) for v in r[1:14]] for r in rows if r[0] == 'js'])
sc = np.array([[float(r[1]), float(r[2])] for r in rows if r[0] == 'scale'])
logs = [(float(r[1]), r[2]) for r in rows if r[0] == 'log']
t_rel = [t for t, m in logs if 'release phase' in m][0]
flange = np.array([np.linalg.norm(tool_point_velocity(r[1:7], r[7:13], 0.0)) for r in js])
ball = np.array([np.linalg.norm(forward(r[1:7], 0.2)[1][:3] @ r[7:13]) for r in js])
win = (js[:, 0] > t_rel - 1.2) & (js[:, 0] < t_rel + 1.0)
winS = (sc[:, 0] > t_rel - 1.2) & (sc[:, 0] < t_rel + 1.0)
scale_vals = sc[winS, 1] / (100.0 if sc[winS, 1].max() > 1.5 else 1.0)
fig, axs = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
axs[0].plot(sc[winS, 0] - t_rel, scale_vals, color=S[0])
axs[0].set_ylabel('speed scaling\n(slider at 100 %)')
axs[0].set_ylim(0, 1.08)
axs[0].annotate(f'min {scale_vals.min():.2f}', (sc[winS, 0][scale_vals.argmin()] - t_rel, scale_vals.min()),
                xytext=(30, 10), textcoords='offset points', fontsize=10, color=TXT, arrowprops=dict(arrowstyle='-', color=TXT2))
axs[1].plot(js[win, 0] - t_rel, flange[win], color=S[0], label='tool flange (tool0)')
axs[1].plot(js[win, 0] - t_rel, ball[win], color=S[1], label='ball point, 20 cm out')
axs[1].axhline(1.35, color=CAP, ls='--', lw=1.3)
axs[1].text(-1.15, 1.38, 'UR tool-speed limit plateau ≈ 1.35 m/s', color=TXT, fontsize=9.5)
axs[1].set_ylabel('measured speed (m/s)')
axs[1].set_xlabel('time relative to the gripper open command (s)')
axs[1].legend(loc='lower left', bbox_to_anchor=(0.42, 0.12))
for ax_ in axs:
    ax_.axvline(0, color=TXT2, ls=':', lw=1.2)
axs[0].set_title('Real UR7e run (data/run1.csv, v4 swing, slider 100 %): the safety system caps the flange')
save(fig, 'fig04_robot_tool_speed_cap.png')
summary['run1'] = {'min_scaling': float(scale_vals.min()), 'flange_peak': float(flange[win].max()),
                   'ball_peak': float(ball[win].max())}

# ---------------------------------------------------------------- 5. v4 vs v6 planned flange speed
fig, ax = plt.subplots(figsize=(12, 5.4))
for cfg, lab, col in [(V4, 'v4 · 2.5 m target (5.06 m/s release)', S[1]), (V6, 'v6 · within cap (2.18 m/s release)', S[0])]:
    p, st = load_whip(cfg)
    tt = np.linspace(0, p.duration, 500)
    sp = np.array([np.linalg.norm(tool_point_velocity(*p.state(t)[:2], 0.0)) for t in tt])
    ax.plot(tt - p.release_time, sp, color=col, label=lab + f', planned flange peak {sp.max():.2f} m/s')
    if cfg == V4:
        lp = LimitedPlayback(p, st['robot_limits'], st['opening_delay_seconds'])
        tr = np.linspace(0, lp.duration, 800)
        spr = np.array([np.linalg.norm(tool_point_velocity(*lp.state(t)[:2], 0.0)) for t in tr])
        ax.plot(tr - lp.release_time, spr, color=col, ls='--', lw=2.4, label='v4 as the robot plays it (model)')
        summary['v4_limited'] = lp.summary()
    summary['peak_' + cfg.stem] = float(sp.max())
ax.axhline(1.35, color=TXT, ls='-', lw=0.8)
ax.axhline(0.97 * 1.35, color=TXT2, ls=':', lw=1.0)
ax.text(-0.68, 1.42, 'cap 1.35 m/s', color=TXT, fontsize=9.5)
ax.text(-0.68, 1.18, 'plan target 97 % of cap', color=TXT2, fontsize=9)
ax.set_xlim(-0.6, 0.95)
ax.set_xlabel('time relative to ball release (s)')
ax.set_ylabel('flange speed (m/s)')
ax.legend(loc='upper right', fontsize=10)
ax.set_title('Stage 4 · Re-planning under the measured limit: v4 gets slowed, v6 is planned to fit')
save(fig, 'fig05_v4_vs_v6_flange.png')

# ---------------------------------------------------------------- 6/7/9. family
import yaml
raw = yaml.safe_load(FAMILY.read_text())
table = raw['throw_ranges']['table']
R = np.array([r['range_m'] for r in table])
REACH = np.array([r['reach_m'] for r in table])
FRAC = np.array([r['speed_fraction'] for r in table])
SIM = np.array([r['sim_landing_m'] for r in table])
cols = [SEQ(i / (len(R) - 1)) for i in range(len(R))]

fam = {}
for r in R:
    p, st = load_whip(FAMILY, float(r))
    fam[float(r)] = (p, st)


def flight_path(p0, v0, w0, z, dt=0.0005):
    p, v, w = (np.array(a, float) for a in (p0, v0, w0))
    path = [p.copy()]
    for _ in range(20000):
        speed = float(np.linalg.norm(v))
        force = (-aim.DYNAMIC * aim.DRAG_COEFFICIENT * speed * v
                 + aim.DYNAMIC * aim.MAGNUS_COEFFICIENT * aim.RADIUS_M * np.cross(w, v))
        acc = force / aim.MASS_KG - np.array([0, 0, aim.GRAVITY])
        p = p + v * dt + 0.5 * acc * dt * dt
        v = v + acc * dt
        w = w - aim.DYNAMIC * aim.SPIN_COEFFICIENT * aim.RADIUS_M ** 3 * float(np.linalg.norm(w)) * w / aim.SHELL_INERTIA * dt
        path.append(p.copy())
        if p[2] <= z and v[2] < 0:
            break
    return np.array(path)


fig, ax = plt.subplots(figsize=(12.5, 6))
fam_rows = []
for c, r in zip(cols, R):
    p, st = fam[float(r)]
    # hand (grasp centre) path during the swing
    tt = np.linspace(0, p.duration, 200)
    hand = np.array([forward(p.state(t)[0], aim.GRASP_OFFSET_M)[0] for t in tt])
    ax.plot(np.hypot(hand[:, 0], hand[:, 1]), hand[:, 2], color=c, lw=1.2, alpha=0.6)
    p0, v0, w0 = aim.release_state(p, st)
    path = flight_path(p0, v0, w0, aim.SIM_FLOOR_Z)
    ax.plot(np.hypot(path[:, 0], path[:, 1]), path[:, 2], color=c, lw=2)
    ax.scatter([math.hypot(*p0[:2])], [p0[2]], s=40, color=c, edgecolor='white', linewidth=1.5, zorder=4)
    v = np.linalg.norm(v0)
    el = math.degrees(math.atan2(v0[2], math.hypot(*v0[:2])))
    fam_rows.append({'range_m': float(r), 'reach_m': float(REACH[list(R).index(r)]), 'fraction': float(FRAC[list(R).index(r)]),
                     'sim_landing_m': float(SIM[list(R).index(r)]), 'ball_speed': float(v), 'elev': el,
                     'release_x': float(math.hypot(*p0[:2])), 'release_z': float(p0[2]),
                     'duration': p.duration, 'accel': st['throw_level']['max_joint_acceleration_rad_s2'],
                     'speed_full': st['throw_level']['speed_m_s_at_full_fraction'],
                     'speed_m_s': st['throw_level']['speed_m_s'],
                     'peak_qd': float(np.abs(p.qd_release).max()),
                     'flange_peak': float(playback(p, st).planned_peak_tool_speed_m_s)})
ax.axhline(aim.SIM_FLOOR_Z, color='#999999', lw=1.2)
ax.text(0.02, aim.SIM_FLOOR_Z + 0.02, 'floor (sim)', color=TXT2, fontsize=9)
for c, r in zip(cols, R):
    ax.text(r, aim.SIM_FLOOR_Z - 0.06, f'{r:.1f}', ha='center', fontsize=9, color=TXT2)
ax.set_xlabel('horizontal distance from the base axis (m)')
ax.set_ylabel('height in base_link (m)')
ax.set_aspect('equal')
ax.set_ylim(aim.SIM_FLOOR_Z - 0.1, 0.45)
ax.set_title('Stage 5 · The ten range_v6 throws: hand path (thin), release (dot), ball flight (thick)')
sm = plt.cm.ScalarMappable(cmap=SEQ, norm=plt.Normalize(R.min(), R.max()))
cb_ = fig.colorbar(sm, ax=ax, fraction=0.025, pad=0.01)
cb_.set_label('target range (m)')
save(fig, 'fig07_family_flights.png')
summary['family'] = fam_rows

# joint velocity profiles across levels
fig, axs = plt.subplots(1, 2, figsize=(13, 5), sharey=True)
for c, r in zip(cols, R):
    p, _ = fam[float(r)]
    tt = np.linspace(0, p.duration, 400)
    qd = np.array([p.state(t)[1] for t in tt])
    axs[0].plot(tt - p.release_time, qd[:, 3], color=c)
    axs[1].plot((tt - p.release_time) / p.duration, qd[:, 3] / FRAC[list(R).index(r)], color=c)
axs[0].set_xlabel('time relative to ball release (s)')
axs[0].set_ylabel('wrist_1 speed (rad/s)')
axs[1].set_xlabel('time / swing duration')
axs[1].set_ylabel('wrist_1 speed ÷ speed_fraction')
axs[1].yaxis.set_tick_params(labelleft=True)
axs[0].set_title('Raw: slower clock for shorter throws')
axs[1].set_title('Normalised: same shape, peak grows with reach')
fig.colorbar(sm, ax=axs, fraction=0.02, pad=0.01).set_label('target range (m)')
save(fig, 'fig09_family_joint_profiles.png')

# ---------------------------------------------------------------- 6 + 8. knobs and continuous interpolation
sweep = np.round(np.arange(0.80, 1.7001, 0.01), 2)
sw = []
for r in sweep:
    hit = aim.landing(str(FAMILY), float(r), aim.SIM_FLOOR_Z)
    p, st = load_whip(FAMILY, float(r))
    sw.append((r, float(np.hypot(*hit['point'])), p.duration, st['throw_level']['reach_m'], st['throw_level']['speed_fraction'],
               st['throw_level']['speed_m_s'], float(np.linalg.norm(hit['release'][1]))))
    print('sweep', r, sw[-1][1], flush=True)
sw = np.array(sw)
np.savetxt(OUT / 'continuous_sweep.csv', sw, delimiter=',', fmt='%.5f',
           header='range_m,model_landing_m,swing_s,reach_m,speed_fraction,release_speed_param_m_s,ball_speed_m_s', comments='')

fig, axs = plt.subplots(1, 2, figsize=(13, 4.8))
axs[0].plot(sweep, sw[:, 3], color=S[0], lw=1.6, label='interpolated (--range)')
axs[0].scatter(R, REACH, s=55, color=S[0], edgecolor='white', linewidth=2, zorder=3, label='table row')
axs[0].set_ylabel('reach_m (release x, m)')
axs[1].plot(sweep, sw[:, 4], color=S[1], lw=1.6, label='interpolated (--range)')
axs[1].scatter(R, FRAC, s=55, color=S[1], edgecolor='white', linewidth=2, zorder=3, label='table row')
axs[1].set_ylabel('speed_fraction')
for a_ in axs:
    a_.set_xlabel('requested range (m)')
    a_.legend(loc='upper left')
axs[0].set_title('Knob 1 · reach: linear in range by construction')
axs[1].set_title('Knob 2 · speed fraction: solved per row (near-linear)')
save(fig, 'fig06_knobs.png')

fig, axs = plt.subplots(2, 1, figsize=(12, 7), sharex=True, gridspec_kw={'height_ratios': [1.4, 1]})
axs[0].plot([0.78, 1.72], [0.78, 1.72], color='#bbbbbb', lw=1, ls='--')
axs[0].plot(sweep, sw[:, 1], color=S[0], label='flight model at every 1 cm of --range')
axs[0].scatter(R, SIM, s=60, color=S[1], edgecolor='white', linewidth=2, zorder=3, label='MuJoCo contact sim (table rows)')
axs[0].set_ylabel('landing distance (m)')
axs[0].legend(loc='upper left')
err = (sw[:, 1] - sweep) * 100
axs[1].plot(sweep, err, color=S[0])
axs[1].scatter(R, (SIM - R) * 100, s=50, color=S[1], edgecolor='white', linewidth=2, zorder=3)
axs[1].axhline(0, color='#999999', lw=1)
axs[1].axhspan(-1, 1, color='#f2f6fc', lw=0)
axs[1].set_ylabel('landing − requested (cm)')
axs[1].set_xlabel('requested range (m)')
axs[1].text(0.81, 0.75, '±1 cm (family tolerance)', fontsize=9, color=TXT2)
axs[0].set_title('Continuous range: interpolating the two knobs between rows keeps the landing on target')
save(fig, 'fig08_interpolation_check.png')
summary['sweep'] = {'max_abs_err_cm': float(np.abs(err).max()), 'mean_abs_err_cm': float(np.abs(err).mean()),
                    'worst_range': float(sweep[np.abs(err).argmax()])}
json.dump(summary, open(OUT / 'summary.json', 'w'), indent=1, default=float)
print(json.dumps({k: summary[k] for k in ('sweep', 'run1', 'v4_fit')}, indent=1))
