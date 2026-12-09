"""Pure OpenCV red-ball detection (no ROS imports, so it can be unit tested)."""
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

_KERNEL = np.ones((3, 3), np.uint8)


@dataclass
class Detection:
    cx: float       # centroid x (pixels)
    cy: float       # centroid y (pixels)
    radius: float   # enclosing-circle radius (pixels)
    area: float     # contour area (pixels^2)


def detect_red_ball(
    frame_bgr: np.ndarray,
    min_radius_px: float = 3.0,
    min_circularity: float = 0.45,
) -> Tuple[Optional[Detection], np.ndarray]:
    """Return (largest round red blob or None, binary mask)."""
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)

    # Red wraps around the hue axis, so two ranges are needed.
    low = cv2.inRange(hsv, (0, 120, 40), (10, 255, 255))
    high = cv2.inRange(hsv, (170, 120, 40), (179, 255, 255))
    mask = cv2.bitwise_or(low, high)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL)

    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best = None
    for contour in contours:
        area = cv2.contourArea(contour)
        if area <= 0:
            continue
        (x, y), radius = cv2.minEnclosingCircle(contour)
        if radius < min_radius_px:
            continue
        # A ball is a filled circle; reject thin / irregular red things.
        if area / (np.pi * radius * radius) < min_circularity:
            continue
        if best is None or radius > best.radius:
            best = Detection(float(x), float(y), float(radius), float(area))
    return best, mask
