"""Contour geometry checks and deterministic k-means splitting for cube clumps."""

import math

import cv2
import numpy as np

from overhead_core.constants import (
    CUBE_CLUMP_KMEANS_ATTEMPTS,
    CUBE_CLUMP_KMEANS_EPSILON,
    CUBE_CLUMP_KMEANS_MAX_ITER,
    CUBE_CLUMP_KMEANS_SEED,
    MIN_CLUMP_CUBES,
)


def compute_contour_geometry(
    contour: np.ndarray,
    area_px: float,
) -> tuple[float, float]:
    """Computes bounding-box aspect ratio and convex-hull solidity for a contour.

    Args:
        contour: OpenCV contour points array.
        area_px: Contour area in pixels.

    Returns:
        Tuple of (aspect_ratio, solidity), where aspect_ratio is >= 1.0 (or inf if
        degenerate) and solidity is in [0.0, 1.0] (0.0 if degenerate).
    """
    _, _, width_px, height_px = cv2.boundingRect(contour)
    min_side_px = min(
        width_px,
        height_px,
    )
    if min_side_px <= 0:
        aspect_ratio = math.inf
    else:
        max_side_px = max(
            width_px,
            height_px,
        )
        aspect_ratio = float(max_side_px / min_side_px)

    hull = cv2.convexHull(contour)
    hull_area_px = float(cv2.contourArea(hull))
    solidity = 0.0 if hull_area_px <= 0.0 else float(area_px / hull_area_px)

    return (
        aspect_ratio,
        solidity,
    )


def split_cube_clump(
    contour: np.ndarray,
    blob_area_px: float,
    cube_count: int,
) -> list[tuple[float, float, float]]:
    """Splits a touching-cube contour into individual cube centers via deterministic k-means.

    Args:
        contour: OpenCV contour points array of the clump.
        blob_area_px: Total contour area in pixels.
        cube_count: Number of cubes estimated inside the clump.

    Returns:
        List of (u_px, v_px, area_px) tuples for each split cube center.
    """
    if cube_count < MIN_CLUMP_CUBES or blob_area_px <= 0.0:
        return []

    x_min_px, y_min_px, width_px, height_px = cv2.boundingRect(contour)
    if width_px <= 0 or height_px <= 0:
        return []

    mask = np.zeros(
        (height_px, width_px),
        dtype=np.uint8,
    )
    offset = np.array(
        [
            x_min_px,
            y_min_px,
        ]
    )
    shifted_contour = contour - offset
    cv2.drawContours(
        mask,
        [shifted_contour],
        -1,
        1,
        thickness=cv2.FILLED,
    )

    nonzero = cv2.findNonZero(mask)
    if nonzero is None or len(nonzero) < cube_count:
        return []

    points = nonzero.reshape(-1, 2).astype(np.float32)
    # Fix OpenCV's RNG seed so k-means++ initialization is repeatable across calls.
    cv2.setRNGSeed(CUBE_CLUMP_KMEANS_SEED)
    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        CUBE_CLUMP_KMEANS_MAX_ITER,
        CUBE_CLUMP_KMEANS_EPSILON,
    )
    _, _, centers = cv2.kmeans(
        points,
        cube_count,
        None,
        criteria,
        CUBE_CLUMP_KMEANS_ATTEMPTS,
        cv2.KMEANS_PP_CENTERS,
    )

    area_per_cube_px = float(blob_area_px / cube_count)
    split_cubes = [
        (
            float(center_x + x_min_px),
            float(center_y + y_min_px),
            area_per_cube_px,
        )
        for center_x, center_y in centers
    ]
    split_cubes.sort()
    return split_cubes
