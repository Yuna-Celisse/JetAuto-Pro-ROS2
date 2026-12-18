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


def test_high_gripper_ignores_larger_green_chassis():
    image = np.full((240, 320, 3), 210, np.uint8)
    green = (0, 120, 0)
    cv2.rectangle(image, (72, 155), (264, 229), green, -1)
    assert detect_target(image, max_aspect=5.5, min_confidence=.45, high_gripper_view=True) is None
    cv2.rectangle(image, (122, 37), (182, 97), green, -1)
    assert detect_target(image).v > 180
    result = detect_target(image, max_aspect=5.5, min_confidence=.45, high_gripper_view=True)
    assert (result.u, result.v) == (152, 67)


def test_chassis_fragments_and_close_up_are_pose_dependent():
    for x,y,w,h in [(105,205,95,34), (60,118,180,52), (117,130,72,109)]:
        image = np.zeros((240, 320, 3), np.uint8)
        cv2.rectangle(image, (x,y), (x+w,y+h), (0,150,0), -1)
        assert detect_target(image, max_aspect=5.5, min_confidence=.45, high_gripper_view=True) is None
        assert detect_target(image, max_aspect=5.5, min_confidence=.45) is not None
