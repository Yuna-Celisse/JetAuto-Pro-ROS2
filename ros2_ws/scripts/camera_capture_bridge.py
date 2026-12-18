#!/usr/bin/env python3
"""Capture one UVC device and fan out raw ROS frames plus JPEG UI frames."""

import argparse
import signal
import socket
import struct
import sys
import threading
import time

import cv2


stop_event = threading.Event()


def handle_signal(_signum, _frame):
    stop_event.set()


def pipeline_for(arguments):
    return (
        'v4l2src device={device} ! '
        'video/x-raw,format=YUY2,width={width},height={height},'
        'framerate=30/1 ! '
        'videorate drop-only=true ! '
        'video/x-raw,format=YUY2,framerate={fps}/1 ! '
        'nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! '
        'nvvidconv ! video/x-raw,format=BGRx ! '
        'appsink drop=true max-buffers=1 sync=false'
    ).format(
        device=arguments.device,
        width=arguments.width,
        height=arguments.height,
        fps=arguments.fps,
    )


def encode_jpeg_frame(frame, quality):
    image = frame[:, :, :3] if frame.ndim == 3 and frame.shape[2] == 4 else frame
    ok, encoded = cv2.imencode(
        '.jpg', image, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError('OpenCV JPEG encoding failed')
    return encoded.tobytes()


def pack_jpeg_frame(payload):
    """Prefix a JPEG frame with its 32-bit big-endian payload length."""
    return struct.pack('>I', len(payload)) + payload


def close_socket(connection):
    if connection is None:
        return
    try:
        connection.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass
    try:
        connection.close()
    except OSError:
        pass


class ClientSlot:
    """Keep one current client and close any replaced/stopped client."""

    def __init__(self, name, wake_event):
        self.name = name
        self._wake_event = wake_event
        self._lock = threading.Lock()
        self._connection = None

    @property
    def client_count(self):
        with self._lock:
            return int(self._connection is not None)

    def get(self):
        with self._lock:
            return self._connection

    def replace(self, connection):
        with self._lock:
            previous = self._connection
            self._connection = connection
        close_socket(previous)
        self._wake_event.set()

    def drop(self, connection):
        with self._lock:
            if self._connection is not connection:
                return
            self._connection = None
        close_socket(connection)
        self._wake_event.set()

    def close(self):
        with self._lock:
            connection = self._connection
            self._connection = None
        close_socket(connection)


def create_listener(port):
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind(('127.0.0.1', port))
    listener.listen(2)
    listener.settimeout(.5)
    return listener


def accept_loop(listener, slot):
    while not stop_event.is_set():
        try:
            connection, _address = listener.accept()
        except socket.timeout:
            continue
        except OSError:
            break
        connection.setsockopt(
            socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        connection.settimeout(1.0)
        slot.replace(connection)
        print(
            'Bridge client connected: %s' % slot.name,
            flush=True,
        )


def send_raw_frame(connection, frame):
    if frame.ndim == 3 and frame.shape[2] == 4:
        payload = frame[:, :, :3].tobytes()
    else:
        payload = frame.tobytes()
    connection.sendall(payload)
    return len(payload)


def run_capture(arguments, raw_slot, jpeg_slot, wake_event):
    capture = None
    stats_started = time.monotonic()
    raw_frames = 0
    raw_bytes = 0
    jpeg_frames = 0
    jpeg_bytes = 0
    try:
        while not stop_event.is_set():
            raw_connection = raw_slot.get()
            jpeg_connection = jpeg_slot.get() if jpeg_slot else None
            if raw_connection is None and jpeg_connection is None:
                if capture is not None:
                    capture.release()
                    capture = None
                    print(
                        'Capture standby: %s' % arguments.device,
                        flush=True,
                    )
                wake_event.wait(.25)
                wake_event.clear()
                continue

            if capture is None:
                capture = cv2.VideoCapture(
                    pipeline_for(arguments), cv2.CAP_GSTREAMER)
                if not capture.isOpened():
                    capture.release()
                    capture = None
                    print(
                        'Unable to open GStreamer capture for ' + arguments.device,
                        file=sys.stderr,
                        flush=True,
                    )
                    if stop_event.wait(.5):
                        break
                    continue
                print(
                    'Capture connected: device=%s %dx%d@%d fps' % (
                        arguments.device, arguments.width, arguments.height,
                        arguments.fps),
                    flush=True,
                )

            ok, frame = capture.read()
            if not ok or frame is None:
                print(
                    'GStreamer capture read failed for ' + arguments.device,
                    file=sys.stderr,
                    flush=True,
                )
                capture.release()
                capture = None
                if stop_event.wait(.25):
                    break
                continue
            if (frame.shape[0] != arguments.height
                    or frame.shape[1] != arguments.width):
                print(
                    'Unexpected frame shape %s for %s' % (
                        frame.shape, arguments.device),
                    file=sys.stderr,
                    flush=True,
                )
                continue

            # Re-read slots each frame so a newer connection is never skipped.
            raw_connection = raw_slot.get()
            if raw_connection is not None:
                try:
                    raw_bytes += send_raw_frame(raw_connection, frame)
                    raw_frames += 1
                except (BrokenPipeError, ConnectionResetError, OSError):
                    raw_slot.drop(raw_connection)

            jpeg_connection = jpeg_slot.get() if jpeg_slot else None
            if jpeg_connection is not None:
                try:
                    jpeg = encode_jpeg_frame(frame, arguments.jpeg_quality)
                    message = pack_jpeg_frame(jpeg)
                    jpeg_connection.sendall(message)
                    jpeg_bytes += len(message)
                    jpeg_frames += 1
                except RuntimeError as exc:
                    print(str(exc), file=sys.stderr, flush=True)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    jpeg_slot.drop(jpeg_connection)

            now = time.monotonic()
            if (arguments.stats_period > 0
                    and now - stats_started >= arguments.stats_period):
                elapsed = now - stats_started
                print(
                    'Bridge stats: %s raw=%.1f fps/%.1f KB/s '
                    'jpeg=%.1f fps/%.1f KB/s clients=raw:%d,jpeg:%d' % (
                        arguments.device,
                        raw_frames / elapsed,
                        raw_bytes / elapsed / 1024.0,
                        jpeg_frames / elapsed,
                        jpeg_bytes / elapsed / 1024.0,
                        raw_slot.client_count,
                        jpeg_slot.client_count if jpeg_slot else 0,
                    ),
                    flush=True,
                )
                stats_started = now
                raw_frames = raw_bytes = 0
                jpeg_frames = jpeg_bytes = 0
    finally:
        if capture is not None:
            capture.release()


def parse_arguments(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--device', required=True)
    parser.add_argument('--width', type=int, default=320)
    parser.add_argument('--height', type=int, default=240)
    parser.add_argument('--fps', type=int, default=15)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--jpeg-port', type=int, default=0)
    parser.add_argument('--jpeg-quality', type=int, default=68)
    parser.add_argument('--stats-period', type=float, default=10.0)
    arguments = parser.parse_args(argv)
    if arguments.port <= 0 or arguments.port > 65535:
        parser.error('--port must be in 1..65535')
    if arguments.jpeg_port < 0 or arguments.jpeg_port > 65535:
        parser.error('--jpeg-port must be 0 or in 1..65535')
    if arguments.jpeg_port and arguments.jpeg_port == arguments.port:
        parser.error('--jpeg-port must differ from --port')
    if not 1 <= arguments.jpeg_quality <= 100:
        parser.error('--jpeg-quality must be in 1..100')
    return arguments


def run_bridge(arguments):
    wake_event = threading.Event()
    raw_slot = ClientSlot('raw ros', wake_event)
    jpeg_slot = (
        ClientSlot('jpeg ui', wake_event) if arguments.jpeg_port else None)
    listeners = []
    threads = []
    try:
        raw_listener = create_listener(arguments.port)
        listeners.append(raw_listener)
        raw_thread = threading.Thread(
            target=accept_loop, args=(raw_listener, raw_slot),
            name='raw-accept', daemon=True)
        raw_thread.start()
        threads.append(raw_thread)
        print(
            'Capture bridge listening: %s raw=%d jpeg=%s' % (
                arguments.device, arguments.port,
                arguments.jpeg_port or 'disabled'),
            flush=True,
        )

        if jpeg_slot is not None:
            jpeg_listener = create_listener(arguments.jpeg_port)
            listeners.append(jpeg_listener)
            jpeg_thread = threading.Thread(
                target=accept_loop, args=(jpeg_listener, jpeg_slot),
                name='jpeg-accept', daemon=True)
            jpeg_thread.start()
            threads.append(jpeg_thread)

        run_capture(arguments, raw_slot, jpeg_slot, wake_event)
    finally:
        stop_event.set()
        wake_event.set()
        raw_slot.close()
        if jpeg_slot is not None:
            jpeg_slot.close()
        for listener in listeners:
            close_socket(listener)
        for thread in threads:
            thread.join(timeout=1.0)
    return 0


def main(argv=None):
    arguments = parse_arguments(argv)
    stop_event.clear()
    signal.signal(signal.SIGTERM, handle_signal)
    signal.signal(signal.SIGINT, handle_signal)
    return run_bridge(arguments)


if __name__ == '__main__':
    sys.exit(main())
