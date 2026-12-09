"""Run the rigid-transform, partial-overlap and failure checks with NumPy alone."""

import numpy as np

from sensors.icp import PlanarICP
from sensors.mapping import transform_points


def test_icp(lidar_in_base=(1.055, 0, 0)):
    rng = np.random.default_rng(26)
    grid = np.arange(-4.0, 4.1, 2.0)
    scan = np.array(np.meshgrid(grid, grid)).reshape(2, -1).T
    scan += rng.uniform(-0.18, 0.18, scan.shape)
    expected = [0.50, 0.30, np.deg2rad(10)]
    reference = transform_points(transform_points(scan, lidar_in_base), expected)
    icp = PlanarICP(lidar_in_base, max_match_m=1.8)
    partial = np.vstack([scan[:18], [[-15, 0], [20, 3], [0, 17], [np.nan, 0]]])
    for name, points in (("full", scan), ("partial", partial)):
        pose, info = icp.localize(points, reference, np.zeros(3))
        assert info["accepted"]
        np.testing.assert_allclose(pose, expected, atol=1e-8)
        print(name, "pose (m, m, deg)", *pose[:2], np.rad2deg(pose[2]), info)
    pose, info = icp.localize(scan + 100, reference, np.zeros(3))
    assert not info["accepted"]
    np.testing.assert_array_equal(pose, np.zeros(3))
    print("no overlap: initial pose retained")


if __name__ == "__main__":
    test_icp()
