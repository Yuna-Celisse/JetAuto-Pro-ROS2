import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from jetauto_vision.camera_node import CameraNode  # noqa: E402


def fourcc(text):
    return sum(ord(char) << (8 * index) for index, char in enumerate(text))


def test_decode_fourcc_reports_yuyv_and_mjpg():
    assert CameraNode._decode_fourcc(fourcc('YUYV')) == 'YUYV'
    assert CameraNode._decode_fourcc(fourcc('MJPG')) == 'MJPG'


def test_decode_fourcc_rejects_missing_value():
    assert CameraNode._decode_fourcc(0) == 'unknown'
