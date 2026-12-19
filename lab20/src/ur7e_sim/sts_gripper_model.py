"""MuJoCo model of the custom three-finger STS3215 gripper, bolted to the Hand-E body.

Geometry comes from lab21/lab22_gripper/cad_v2/ASSEMBLY_REFERENCE_DO_NOT_PRINT.stl, drawn closed
around the 40 mm ball. CAD frame, mm: +z points back toward the robot, fingers hang down -z.

The U bracket bolts to the two holes on each side face of the Hand-E body (18 mm apart, faces
62 mm apart, 0.086 m from the flange). That puts the ball 0.2095 m from the flange.
The Hand-E's own fingers are taken off (hidden here).
Orientation: the servo block labelled BACK (video IMG_2463.MOV, CAD +y) faces tool -y, which points
backward during the swing: one finger behind the ball, two in front. --flip turns it round.
ASSUMED masses: bracket + servos 0.40 kg, each finger 8 g. Ball on PLA friction 0.3.

Finger meshes are only for looks (MuJoCo would collide with their convex hull, filling the curve);
the ball touches a chain of capsules along each finger and a disc under the servos.
"""
import math
from pathlib import Path

import mujoco
import numpy as np

import hande_model

CAD = Path(__file__).resolve().parents[3] / 'lab21' / 'lab22_gripper' / 'cad_v2'
ASSEMBLY = CAD / 'ASSEMBLY_REFERENCE_DO_NOT_PRINT.stl'
HANDE_HOLE_M = 0.086            # flange -> screw holes on the Hand-E body (base_0.stl z 0.076 + 0.01)
BRACKET_HOLE_MM = 48.0          # CAD z of the bracket's screw holes
CAGE_MM = -75.5                 # CAD z of the caged ball's centre (most clearance on the axis)
BALL_M = HANDE_HOLE_M + (BRACKET_HOLE_MM - CAGE_MM) / 1000    # 0.2095
FINGER_ANGLES_DEG = (92.5, -27.5, -147.5)
HINGE_R_MM, HINGE_Z_MM = 31.0, -41.5
FINGER_T_MM = 3.3               # blade centre, off the hinge's mid plane
# Blade centreline (radius from the gripper axis, CAD z), measured from the mesh, and half thickness.
BLADE_MM = ((30.4, -54.5), (31.2, -64.5), (30.1, -72.5), (27.3, -80.5), (23.8, -86.5), (21.8, -90.5))
BLADE_RADIUS_MM = 2.2
FRICTION = 0.3


def _read_stl(path):
    raw = Path(path).read_bytes()
    count = int.from_bytes(raw[80:84], 'little')
    if len(raw) != 84 + 50 * count:
        raise SystemExit(f'{path} is not a binary STL')
    record = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(raw, dtype=record, offset=84)['v'].copy()


def _write_stl(triangles):
    record = np.zeros(len(triangles), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    record['v'] = triangles
    return bytes(80) + len(triangles).to_bytes(4, 'little') + record.tobytes()


def _parts(triangles):
    """Split a mesh into its connected pieces."""
    _, index = np.unique(np.round(triangles.reshape(-1, 3), 3), axis=0, return_inverse=True)
    index = index.reshape(-1, 3)
    parent = list(range(index.max() + 1))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for a, b, c in index:
        parent[root(b)] = root(a)
        parent[root(c)] = root(a)
    label = np.array([root(i) for i in index[:, 0]])
    return [triangles[label == value] for value in np.unique(label)]


def meshes():
    """{file name: STL bytes}: printed body, side bars, and one mesh per finger (FINGER_ANGLES_DEG order)."""
    base, fingers = [], {}
    for part in _parts(_read_stl(ASSEMBLY)):
        points = part.reshape(-1, 3)
        if points[:, 2].min() < -85:      # only the fingers reach this low
            x, y = (points[:, :2].max(0) + points[:, :2].min(0)) / 2
            heading = math.degrees(math.atan2(y, x))
            angle = min(FINGER_ANGLES_DEG, key=lambda a: abs((heading - a + 180) % 360 - 180))
            fingers[angle] = part
        else:
            base.append(part)
    if sorted(fingers) != sorted(FINGER_ANGLES_DEG):
        raise SystemExit(f'{ASSEMBLY.name}: expected three fingers, found {sorted(fingers)}')
    base.sort(key=len)  # the largest piece is the printed body with its servos; the rest are bars
    out = {'sts_base.stl': _write_stl(base[-1]), 'sts_bars.stl': _write_stl(np.concatenate(base[:-1]))}
    for i, angle in enumerate(FINGER_ANGLES_DEG):
        out[f'sts_finger{i}.stl'] = _write_stl(fingers[angle])
    return out


def _vec(values):
    return ' '.join(f'{v:.6f}' for v in values)


def _contact(name):
    # contype 0: the gripper's parts never collide with each other, only with the ball.
    return f'name="{name}" contype="0" conaffinity="1" friction="{FRICTION} 0.005 0.0001" priority="2" group="3"'


def _gripper_xml(ball_m, flip):
    # CAD y (bracket uprights) lies across the Hand-E jaw axis (tool y); CAD -z points away from the flange.
    quat = (0, 1, 0, 0) if not flip else (0, 0, 1, 0)
    origin = ball_m + CAGE_MM / 1000
    fingers = []
    for i, angle in enumerate(FINGER_ANGLES_DEG):
        a = math.radians(angle)
        out = np.array([math.cos(a), math.sin(a), 0.0])
        side = np.array([-math.sin(a), math.cos(a), 0.0])
        hinge = out * HINGE_R_MM / 1000 + np.array([0, 0, HINGE_Z_MM / 1000])
        points = [out * r / 1000 + side * FINGER_T_MM / 1000 + np.array([0, 0, z / 1000]) - hinge
                  for r, z in BLADE_MM]
        capsules = ''.join(
            f'<geom {_contact(f"sts_blade{i}_{j}")} type="capsule" size="{BLADE_RADIUS_MM / 1000}" '
            f'fromto="{_vec(p)} {_vec(q)}" mass="0" rgba="0 1 0 0.4"/>'
            for j, (p, q) in enumerate(zip(points, points[1:])))
        # Positive angle opens: the tip moves away from the gripper axis.
        fingers.append(
            f'<body name="sts_finger{i}" pos="{_vec(hinge)}">'
            f'<joint name="sts_joint{i}" type="hinge" axis="{_vec(-side)}" armature="0.002" damping="0.02"/>'
            f'<inertial pos="{_vec(points[2])}" mass="0.008" diaginertia="4e-6 4e-6 1e-6"/>'
            f'<geom type="mesh" mesh="sts_finger{i}" pos="{_vec(-hinge)}" mass="0" contype="0" conaffinity="0" '
            f'group="2" rgba="0.08 0.08 0.08 1"/>{capsules}</body>')
    return (f'<body name="sts_gripper" pos="0 0 {origin:.6f}" quat="{_vec(quat)}">'
            '<inertial pos="0 0 -0.02" mass="0.40" diaginertia="0.0009 0.0009 0.0011"/>'
            '<geom type="mesh" mesh="sts_base" mass="0" contype="0" conaffinity="0" group="2" rgba="0.95 0.75 0.1 1"/>'
            '<geom type="mesh" mesh="sts_bars" mass="0" contype="0" conaffinity="0" group="2" rgba="0.08 0.08 0.08 1"/>'
            f'<geom {_contact("sts_ceiling")} type="cylinder" pos="0 0 -0.0499" size="0.015 0.005" mass="0" rgba="0 1 0 0.4"/>'
            f'<site name="sts_cage" pos="0 0 {CAGE_MM / 1000}" size="0.002" rgba="1 0 0 0.5"/>'
            + ''.join(fingers) + '</body>')


def load_scene(ball_m=BALL_M, mount_m=0.9, flip=False):
    """The Hand-E scene (its fingers hidden) with the custom gripper fixed to its body."""
    xml = hande_model.scene_xml()
    assets = meshes()
    mesh_xml = ''.join(f'<mesh name="{name[:-4]}" file="{name}" scale="0.001 0.001 0.001"/>' for name in assets)
    servos = ''.join(f'<position name="sts_servo{i}" joint="sts_joint{i}" kp="60" kv="0.8" forcerange="-3 3"/>'
                     for i in range(3))
    for old, new in (('</asset>', mesh_xml + '</asset>'),
                     ('<body name="gripper">', '<body name="gripper">' + _gripper_xml(ball_m, flip)),
                     ('</actuator>', servos + '</actuator>'),
                     ('name="robot_mount" pos="0 0 0.9"', f'name="robot_mount" pos="0 0 {mount_m}"')):
        if xml.count(old) != 1:
            raise SystemExit(f'hande_model.py changed: expected one {old}')
        xml = xml.replace(old, new)
    model = mujoco.MjModel.from_xml_string(xml, assets)
    for i in range(model.ngeom):
        if model.geom(i).name.startswith(('hande_visual_left', 'hande_visual_right')):
            model.geom_rgba[i, 3] = 0
    return model, mujoco.MjData(model)
