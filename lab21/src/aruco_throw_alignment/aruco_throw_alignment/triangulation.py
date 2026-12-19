"""Two-view ArUco corner triangulation in the robot base frame."""

import cv2
import numpy as np


def triangulate_center(first, second, k, d, marker_size, pixel_limit, diagnostics=None):
    """Views are (base-from-camera rotation, camera origin in base, image corners)."""
    baseline = float(np.linalg.norm(first[1] - second[1]))
    if diagnostics is not None:
        diagnostics["baseline_m"] = baseline
    if baseline < 0.02:
        raise ValueError(f"camera baseline {baseline:.3f} m is below 0.02 m")
    normalized = [cv2.undistortPoints(np.asarray(view[2], dtype=float).reshape(4, 1, 2), k, d)
                  .reshape(4, 2) for view in (first, second)]
    matrices = [np.column_stack((r.T, -r.T @ t)) for r, t, _ in (first, second)]
    rays = [r @ np.r_[xy.mean(axis=0), 1.0] for (r, _, _), xy in zip((first, second), normalized)]
    cosine = np.dot(*rays) / (np.linalg.norm(rays[0]) * np.linalg.norm(rays[1]))
    parallax = float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))
    if diagnostics is not None:
        diagnostics["parallax_deg"] = parallax
    if parallax < 1.5:
        raise ValueError(f"parallax {parallax:.2f} deg is below 1.5 deg")
    homogeneous = cv2.triangulatePoints(*matrices, normalized[0].T, normalized[1].T)
    if np.any(np.abs(homogeneous[3]) < 1e-9):
        raise ValueError("triangulation returned a point at infinity")
    corners = np.ascontiguousarray((homogeneous[:3] / homogeneous[3]).T)
    for matrix, (_, _, pixels) in zip(matrices, (first, second)):
        if np.any((corners @ matrix[:, :3].T + matrix[:, 3])[:, 2] <= 0):
            raise ValueError("triangulated tag is behind a camera")
        rv, _ = cv2.Rodrigues(matrix[:, :3])
        predicted, _ = cv2.projectPoints(corners, rv, matrix[:, 3], k, d)
        if np.max(np.linalg.norm(predicted.reshape(4, 2) - pixels, axis=1)) > pixel_limit:
            raise ValueError("triangulated corners exceed reprojection limit")
    sides = np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1)
    if np.any(np.abs(sides / marker_size - 1) > 0.25):
        raise ValueError("reconstructed sides differ from configured tag size by over 25%")
    return corners.mean(axis=0), baseline, parallax
