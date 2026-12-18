import importlib.util
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest


BRIDGE_PATH = (
    Path(__file__).resolve().parents[3]
    / 'scripts'
    / 'camera_capture_bridge.py'
)
SPEC = importlib.util.spec_from_file_location('camera_capture_bridge', BRIDGE_PATH)
BRIDGE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(BRIDGE)


def test_pack_jpeg_frame_prefixes_big_endian_length():
    payload = b'\xff\xd8test\xff\xd9'
    packed = BRIDGE.pack_jpeg_frame(payload)
    assert packed[:4] == struct.pack('>I', len(payload))
    assert packed[4:] == payload


def test_parse_arguments_accepts_ui_jpeg_port():
    args = BRIDGE.parse_arguments([
        '--device', '/dev/video0',
        '--port', '8765',
        '--jpeg-port', '8775',
        '--jpeg-quality', '68',
    ])
    assert args.device == '/dev/video0'
    assert args.port == 8765
    assert args.jpeg_port == 8775
    assert args.jpeg_quality == 68


def test_parse_arguments_rejects_same_raw_and_jpeg_port():
    with pytest.raises(SystemExit):
        BRIDGE.parse_arguments([
            '--device', '/dev/video0',
            '--port', '8765',
            '--jpeg-port', '8765',
        ])


def test_client_slot_replaces_and_drops_only_current_client():
    wake = BRIDGE.threading.Event()
    slot = BRIDGE.ClientSlot('test', wake)

    first = SimpleNamespace(
        shutdown=lambda *_: None,
        close=lambda: setattr(first, 'closed', True),
        closed=False,
    )
    second = SimpleNamespace(
        shutdown=lambda *_: None,
        close=lambda: setattr(second, 'closed', True),
        closed=False,
    )

    slot.replace(first)
    slot.replace(second)
    assert first.closed
    assert not second.closed
    assert slot.get() is second

    slot.drop(first)
    assert slot.get() is second
    slot.drop(second)
    assert second.closed
    assert slot.client_count == 0


def test_capture_loop_fans_out_raw_bytes_and_framed_jpeg(monkeypatch):
    class FakeConnection:
        def __init__(self):
            self.sent = bytearray()
            self.closed = False

        def sendall(self, data):
            self.sent.extend(data)

        def shutdown(self, *_args):
            pass

        def close(self):
            self.closed = True

    class FakeCapture:
        def __init__(self, *_args):
            self.frames = 0
            self.released = False

        def isOpened(self):
            return True

        def read(self):
            self.frames += 1
            frame = np.zeros((240, 320, 4), dtype=np.uint8)
            frame[:, :, 2] = 240
            BRIDGE.stop_event.set()
            return True, frame

        def release(self):
            self.released = True

    wake = BRIDGE.threading.Event()
    raw_slot = BRIDGE.ClientSlot('raw', wake)
    jpeg_slot = BRIDGE.ClientSlot('jpeg', wake)
    raw_connection = FakeConnection()
    jpeg_connection = FakeConnection()
    raw_slot.replace(raw_connection)
    jpeg_slot.replace(jpeg_connection)
    arguments = SimpleNamespace(
        device='/dev/video0',
        width=320,
        height=240,
        fps=15,
        jpeg_quality=68,
        stats_period=0.0,
    )

    BRIDGE.stop_event.clear()
    monkeypatch.setattr(
        BRIDGE.cv2, 'VideoCapture', lambda *_args: FakeCapture())
    try:
        BRIDGE.run_capture(arguments, raw_slot, jpeg_slot, wake)
    finally:
        BRIDGE.stop_event.clear()

    assert len(raw_connection.sent) == 320 * 240 * 3
    length = struct.unpack('>I', bytes(jpeg_connection.sent[:4]))[0]
    assert length == len(jpeg_connection.sent) - 4
    decoded = cv2.imdecode(
        np.frombuffer(jpeg_connection.sent[4:], dtype=np.uint8),
        cv2.IMREAD_COLOR,
    )
    assert decoded.shape == (240, 320, 3)
