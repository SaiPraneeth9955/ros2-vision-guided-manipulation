"""Segment the configured red cube and reconstruct its visible top surface."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Detection:
    pixel: tuple[float, float]
    depth: float
    point: np.ndarray
    area: int
    box: tuple[int, int, int, int]


def reconstruct(u: float, v: float, depth: float, intrinsics: np.ndarray) -> np.ndarray:
    fx, fy, cx, cy = intrinsics
    if not np.isfinite([u, v, depth, fx, fy, cx, cy]).all() or min(depth, fx, fy) <= 0:
        raise ValueError("Invalid depth or calibration")
    return np.array([(u - cx) * depth / fx, (v - cy) * depth / fy, depth])


def transform_point(point: np.ndarray, xyz: np.ndarray, xyzw: np.ndarray) -> np.ndarray:
    if point.shape != (3,) or xyz.shape != (3,) or xyzw.shape != (4,):
        raise ValueError("Unexpected transform dimensions")
    norm = np.linalg.norm(xyzw)
    if not np.isfinite([*point, *xyz, norm]).all() or abs(norm - 1.0) > 1e-3:
        raise ValueError("Invalid rigid transform")
    axis = xyzw[:3] / norm
    term = 2 * np.cross(axis, point)
    return xyz + point + xyzw[3] / norm * term + np.cross(axis, term)


def locate(
    bgr: np.ndarray, depth: np.ndarray, encoding: str, intrinsics: np.ndarray
) -> Detection | None:
    if bgr.ndim != 3 or bgr.shape[2] != 3 or bgr.shape[:2] != depth.shape:
        raise ValueError("RGB/depth shapes do not match")
    if encoding == "32FC1":
        metres = depth
    elif encoding == "16UC1":
        metres = depth.astype(np.float32) * 0.001
    else:
        raise ValueError(f"Unsupported depth encoding {encoding}")
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    red = cv2.inRange(hsv, (0, 130, 50), (12, 255, 255))
    red |= cv2.inRange(hsv, (168, 130, 50), (179, 255, 255))
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(red)
    if count < 2:
        return None
    component = int(np.argmax(stats[1:, cv2.CC_STAT_AREA])) + 1
    x, y, width, height, area = map(int, stats[component])
    if not 18 <= area <= bgr.shape[0] * bgr.shape[1] * 0.05 or min(width, height) < 4:
        return None
    inner = cv2.erode((labels == component).astype(np.uint8), np.ones((3, 3), np.uint8)) != 0
    valid = inner & np.isfinite(metres) & (metres > 0.08) & (metres < 2.5)
    if np.count_nonzero(valid) < max(8, np.count_nonzero(inner) // 2):
        return None
    values = metres[valid]
    # Reject mixed depths before taking the median of the coherent near surface.
    near_surface = values <= np.percentile(values, 25) + 0.012
    if np.count_nonzero(near_surface) < values.size * 0.5:
        return None
    distance = float(np.median(values[near_surface]))
    u, v = (float(value) for value in centroids[component])
    return Detection((u, v), distance, reconstruct(u, v, distance, intrinsics),
                     area, (x, y, width, height))
