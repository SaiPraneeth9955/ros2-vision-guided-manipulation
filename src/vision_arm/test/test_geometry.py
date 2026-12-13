import numpy as np
import pytest

from vision_perception.geometry import locate, reconstruct, transform_point


@pytest.fixture
def rgbd():
    image = np.zeros((100, 120, 3), dtype=np.uint8)
    image[30:42, 64:76, 2] = 255
    depth = np.full((100, 120), 0.875, dtype=np.float32)
    return image, depth, np.array([180.0, 181.0, 59.5, 49.5])


def test_robust_reconstruction(rgbd):
    image, depth, intrinsics = rgbd
    depth[33, 68] = np.inf
    depth[35, 71] = 2.2
    depth[34, 71] = 0
    detection = locate(image, depth, "32FC1", intrinsics)
    assert detection is not None
    assert detection.pixel == pytest.approx((69.5, 35.5))
    assert detection.depth == pytest.approx(0.875)
    assert detection.point == pytest.approx([10 * 0.875 / 180, -14 * 0.875 / 181, 0.875])


def test_millimetres(rgbd):
    image, depth, intrinsics = rgbd
    detection = locate(image, np.rint(depth * 1000).astype(np.uint16), "16UC1", intrinsics)
    assert detection.depth == pytest.approx(0.875)


@pytest.mark.parametrize("bad_depth", [0.0, np.nan, np.inf, -1.0, 20.0])
def test_invalid_depth(rgbd, bad_depth):
    image, depth, intrinsics = rgbd
    depth[:] = bad_depth
    assert locate(image, depth, "32FC1", intrinsics) is None


def test_zero_detection_and_invalid_calibration(rgbd):
    image, depth, intrinsics = rgbd
    with pytest.raises(ValueError, match="calibration"):
        reconstruct(0, 0, 1, np.zeros(4))
    image[:] = 0
    assert locate(image, depth, "32FC1", intrinsics) is None
    with pytest.raises(ValueError, match="shapes"):
        locate(image[:-1], depth, "32FC1", intrinsics)


def test_camera_optical_to_base():
    xyz = np.array([0.48, 0.0, 1.18])
    q = np.array([2 ** -0.5, -2 ** -0.5, 0.0, 0.0])
    assert transform_point(np.array([0.1, -0.2, 0.8]), xyz, q) == pytest.approx([0.68, -0.1, 0.38])
    with pytest.raises(ValueError, match="rigid"):
        transform_point(xyz, xyz, q * 2)
