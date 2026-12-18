import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from jetauto_vision.detector import detect_target  # noqa: E402


def image_with_square(color):
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(image, (280, 200), (360, 280), color, -1)
    return image


def test_detect_red_green_blue_centers():
    for expected, bgr in (
        ('red', (0, 0, 255)),
        ('green', (0, 255, 0)),
        ('blue', (255, 0, 0)),
    ):
        result = detect_target(image_with_square(bgr))
        assert result is not None
        assert result.color == expected
        assert abs(result.u - 320) < 2
        assert abs(result.v - 240) < 2
        assert result.area > 5000


def test_tiny_object_and_roi_are_rejected():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(image, (10, 10), (25, 25), (0, 0, 255), -1)
    assert detect_target(image) is None
    image2 = image_with_square((0, 0, 255))
    assert detect_target(image2, roi=(0, 0, 200, 480)) is None
