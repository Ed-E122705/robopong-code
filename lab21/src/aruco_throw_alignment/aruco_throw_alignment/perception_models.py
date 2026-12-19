"""Pose estimators. Camera transforms map optical coordinates into base_link."""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares

from . import perception_eval as ev


@dataclass
class View:
    R: np.ndarray
    t: np.ndarray
    corners: np.ndarray
    point: np.ndarray
    error: float
    variance: float


def pnp(row, method, size, k, d, limit):
    obj = ev._object_points(size)
    pixels = row["corners"]
    if method in ("LM", "VVS"):
        _, pos, rot = min(row["candidates"], key=lambda c: c[0])
        refine = getattr(cv2, "solvePnPRefine" + method)
        rv, tv = refine(obj, pixels, k, d, cv2.Rodrigues(rot)[0], pos.copy().reshape(3, 1))
    else:
        ok, rv, tv = cv2.solvePnP(obj, pixels, k, d, flags=getattr(cv2, "SOLVEPNP_" + method))
        if not ok:
            return None
    prediction = cv2.projectPoints(obj, rv, tv, k, d)[0].reshape(4, 2)
    rms = np.sqrt(np.mean(np.sum((prediction - pixels)**2, axis=1)))
    frame = row["frame"]
    if tv.ravel()[2] > 0 and rms <= limit:
        return frame.translation + frame.rotation @ tv.ravel()


def fit_planes(points):
    """Fit z = ax + by + c using depth-derived marker centers only."""
    if len(points) < 5:
        return {}
    points = np.asarray(points)
    A = np.column_stack((points[:, :2], np.ones(len(points))))
    if np.linalg.cond(A) > 100:
        return {}
    z = points[:, 2]
    plane = np.linalg.lstsq(A, z, rcond=None)[0]
    def residual(coefficients):
        a, b, c = coefficients
        return a * points[:, 0] + b * points[:, 1] + c - z

    robust = least_squares(residual, plane, loss="soft_l1", f_scale=.005)
    return {"least_squares": plane, "robust": robust.x}


def intersect(row, plane, four, k):
    a, b, c = plane
    frame = row["frame"]
    if four:
        rays = np.column_stack((row["undistorted"], np.ones(4))) @ np.linalg.inv(k).T
    else:
        rays = row["ray"][None, :]
    directions = rays @ frame.rotation.T
    normal = np.array([-a, -b, 1.])
    denom = directions @ normal
    if np.any(denom >= -1e-6):
        return None
    distance = (c - frame.translation @ normal) / denom
    if np.all(distance > 0):
        return frame.translation + np.mean(directions * distance[:, None], axis=0)


def joint_pose(views, k, d, size, constraint, floor, limit):
    fit = fit_square(views, k, d, size, constraint, floor, limit)
    return fit[0] if fit is not None else None


def fit_square(views, k, d, size, constraint, floor, limit):
    """Fit one rigid square to all views, keeping camera poses fixed."""
    obj = ev._object_points(size)
    v = views[0]
    solutions = ev.pnp_candidates(v.corners, size, k, d)
    if not solutions:
        return None
    rot = v.R @ min(solutions, key=lambda c: c[0])[2]
    center = np.median([v.point for v in views], axis=0)
    if constraint == "free":
        x0 = np.r_[center, cv2.Rodrigues(rot)[0].ravel()]
    else:
        x0 = np.r_[center[:2] if constraint == "floor" else center, np.arctan2(rot[1, 0], rot[0, 0])]

    def pose(x):
        pos = np.r_[x[:2], floor] if constraint == "floor" else x[:3]
        angles = x[3:] if constraint == "free" else np.array([0., 0., x[-1]])
        return pos, cv2.Rodrigues(angles)[0]

    def residual(x):
        pos, rotation = pose(x)
        world = obj @ rotation.T + pos
        return np.concatenate([(project(world, view, k, d) - view.corners).ravel() for view in views])

    result = least_squares(residual, x0, loss="soft_l1", max_nfev=40)
    pos, rotation = pose(result.x)
    rms = np.sqrt(2 * np.mean(result.fun**2))
    if (result.success and rms <= limit
            and all(((pos - v.t) @ v.R)[2] > 0 for v in views)):
        return pos, rotation, rms


def project(points, v, k, d):
    camera = np.ascontiguousarray((points - v.t) @ v.R)
    return cv2.projectPoints(camera, np.zeros(3), np.zeros(3), k, d)[0].reshape(-1, 2)


def triangulate(views, k, d, limit, refine):
    """Linear multiview DLT, optionally followed by robust reprojection refinement."""
    blocks = []
    rays = []
    for v in views:
        xy = cv2.undistortPoints(v.corners, k, d).reshape(4, 2)
        ray = v.R @ np.r_[xy.mean(axis=0), 1.]
        rays.append(ray / np.linalg.norm(ray))
        P = np.column_stack((v.R.T, -v.R.T @ v.t))
        blocks.append(xy[:, :, None] * P[2] - P[:2])
    if not any(np.linalg.norm(views[i].t - views[j].t) >= .02
               and rays[i] @ rays[j] <= np.cos(np.deg2rad(1.5))
               for i in range(len(views)) for j in range(i)):
        return None
    x = np.linalg.svd(np.concatenate(blocks, axis=1), full_matrices=False)[2][:, -1]
    if np.any(abs(x[:, 3]) < 1e-9):
        return None
    corners = x[:, :3] / x[:, 3:]

    def residual(flat):
        return np.concatenate([project(flat.reshape(4, 3), v, k, d) - v.corners for v in views])

    if refine:
        result = least_squares(lambda x: residual(x).ravel(), corners.ravel(), loss="soft_l1", max_nfev=25)
        if not result.success:
            return None
        corners = result.x.reshape(4, 3)
    if (all(np.all(((corners - v.t) @ v.R)[:, 2] > 0) for v in views)
            and np.max(np.linalg.norm(residual(corners), axis=1)) <= limit):
        return corners.mean(axis=0)


FUSIONS = ("median", "mean", "geometric", "trimmed", "reprojection", "size", "variance", "huber")


def fuse(views, method):
    points = np.array([v.point for v in views])
    if method == "median":
        return np.median(points, axis=0)
    if method == "mean" or len(points) < 2:
        return points.mean(axis=0)
    if method == "trimmed":
        return (np.sort(points, axis=0)[1:-1] if len(points) >= 3 else points).mean(axis=0)
    if method in ("geometric", "huber"):
        center = points.mean(axis=0)
        for _ in range(40):
            distances = np.linalg.norm(points - center, axis=1)
            weights = 1 / np.maximum(distances, .01 if method == "huber" else 1e-7)
            updated = np.average(points, axis=0, weights=weights)
            if np.linalg.norm(updated - center) < 1e-7:
                break
            center = updated
        return updated
    if method == "size":
        weights = [np.linalg.norm(v.corners[0] - v.corners[2])**2 for v in views]
    elif method == "variance":
        weights = [1 / max(v.variance, 1e-6) for v in views]
    else:
        weights = [1 / max(v.error, .05)**2 for v in views]
    return np.average(points, axis=0, weights=weights)
