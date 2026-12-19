"""Offline geometry checks with known poses; no ROS or camera required."""
import numpy as np
import pytest

from aruco_throw_alignment.perception_eval import read_truth
from aruco_throw_alignment.perception_models import View, joint_pose, triangulate
from aruco_throw_alignment.triangulation import triangulate_center


def test_floor_pose_and_triangulation_in_base_link():
    k = np.array([[921., 0., 640.], [0., 922., 360.], [0., 0., 1.]])
    d = np.zeros(5)
    center = np.array([.03, .01, -.84])
    corners = center + .024 * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]])
    views = []
    for x in (-.11, 0., .11):
        origin = np.array([x, 0., .4])
        rotation = np.diag([1., -1., -1.])
        pixels = (corners - origin) @ rotation @ k.T
        views.append(View(rotation, origin, pixels[:, :2] / pixels[:, 2:], center+.005, 0., 0.))
    for constraint in ("floor", "horizontal", "free"):
        result = joint_pose(views, k, d, .048, constraint, -.84, 2.)
        np.testing.assert_allclose(result, center, atol=1e-5)
    for refine in (False, True):
        np.testing.assert_allclose(triangulate(views, k, d, 2., refine), center, atol=1e-5)
    first, last = [(v.R, v.t, v.corners) for v in views[::2]]
    np.testing.assert_allclose(triangulate_center(first, last, k, d, .048, 2.)[0], center)
    with pytest.raises(ValueError, match="baseline"):
        triangulate_center(first, first, k, d, .048, 2.)


def test_unfilled_or_duplicate_measurements_cannot_start_sweep(tmp_path):
    truth = tmp_path / "layout.yaml"
    for pairs in ("[[3, 4, null]]", "[[3, 4, .5], [4, 3, .6]]"):
        truth.write_text(f"pairs: {pairs}")
        with pytest.raises(SystemExit, match="measurements"):
            read_truth(truth)
