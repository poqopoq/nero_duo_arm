"""OpenCV HSV blob detection used by the pick-flow detector node."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

import cv2
import numpy as np


@dataclass(frozen=True)
class BlobDetection:
    detected: bool
    in_grasp_zone: bool
    confidence: float
    area_ratio: float
    bbox: Optional[tuple[int, int, int, int]]
    center_px: Optional[tuple[int, int]]


def _validate_hsv(values: Sequence[int], name: str) -> np.ndarray:
    if len(values) != 3:
        raise ValueError(f'{name} must contain three HSV values')
    low = np.array(values, dtype=np.int16)
    if (low[0] < 0 or low[0] > 180 or low[1] < 0 or low[1] > 255
            or low[2] < 0 or low[2] > 255):
        raise ValueError(f'{name} is outside the OpenCV HSV range')
    low[0] = min(low[0], 179)
    return low.astype(np.uint8)


def detect_hsv_blob(
    image_bgr: np.ndarray,
    hsv_lower: Sequence[int],
    hsv_upper: Sequence[int],
    grasp_zone: Sequence[float],
    min_area_ratio: float,
    hsv_lower_2: Sequence[int] | None = None,
    hsv_upper_2: Sequence[int] | None = None,
) -> BlobDetection:
    """Detect the largest HSV blob and test whether its center is in the zone."""
    if image_bgr is None or image_bgr.ndim != 3 or image_bgr.shape[2] != 3:
        raise ValueError('image_bgr must be a BGR image')
    if len(grasp_zone) != 4:
        raise ValueError('grasp_zone must be [x_min, y_min, x_max, y_max]')
    if min_area_ratio <= 0.0:
        raise ValueError('min_area_ratio must be positive')

    lower = _validate_hsv(hsv_lower, 'hsv_lower')
    upper = _validate_hsv(hsv_upper, 'hsv_upper')
    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lower, upper)
    if hsv_lower_2 is not None and hsv_upper_2 is not None:
        lower_2 = _validate_hsv(hsv_lower_2, 'hsv_lower_2')
        upper_2 = _validate_hsv(hsv_upper_2, 'hsv_upper_2')
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower_2, upper_2))

    kernel = np.ones((5, 5), dtype=np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    image_area = float(image_bgr.shape[0] * image_bgr.shape[1])
    if not contours:
        return BlobDetection(False, False, 0.0, 0.0, None, None)

    contour = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(contour))
    area_ratio = area / max(image_area, 1.0)
    if area_ratio < min_area_ratio:
        return BlobDetection(False, False, 0.0, area_ratio, None, None)

    x, y, width, height = cv2.boundingRect(contour)
    center = (x + width // 2, y + height // 2)
    x_min, y_min, x_max, y_max = (float(value) for value in grasp_zone)
    zone_x_min = int(round(min(x_min, x_max) * image_bgr.shape[1]))
    zone_x_max = int(round(max(x_min, x_max) * image_bgr.shape[1]))
    zone_y_min = int(round(min(y_min, y_max) * image_bgr.shape[0]))
    zone_y_max = int(round(max(y_min, y_max) * image_bgr.shape[0]))
    in_zone = (
        zone_x_min <= center[0] <= zone_x_max
        and zone_y_min <= center[1] <= zone_y_max
    )
    confidence = min(1.0, area_ratio / max(min_area_ratio, 1e-9))
    return BlobDetection(
        detected=True,
        in_grasp_zone=in_zone,
        confidence=confidence,
        area_ratio=area_ratio,
        bbox=(x, y, width, height),
        center_px=center,
    )


def draw_overlay(
    image_bgr: np.ndarray,
    result: BlobDetection,
    grasp_zone: Sequence[float],
) -> np.ndarray:
    """Return a BGR debug image with the grasp zone and detection overlay."""
    image = image_bgr.copy()
    height, width = image.shape[:2]
    x_min, y_min, x_max, y_max = (float(value) for value in grasp_zone)
    p1 = (int(round(min(x_min, x_max) * width)),
          int(round(min(y_min, y_max) * height)))
    p2 = (int(round(max(x_min, x_max) * width)),
          int(round(max(y_min, y_max) * height)))
    cv2.rectangle(image, p1, p2, (0, 255, 255), 2)
    if result.bbox is not None:
        x, y, w, h = result.bbox
        color = (0, 255, 0) if result.in_grasp_zone else (0, 0, 255)
        cv2.rectangle(image, (x, y), (x + w, y + h), color, 2)
        if result.center_px is not None:
            cv2.circle(image, result.center_px, 5, color, -1)
    return image
