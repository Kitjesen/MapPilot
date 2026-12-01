#!/usr/bin/env python3
"""Stream color frames from LTCSHM01 POSIX SHM to MPEG-TS stdout for go2rtc."""

from __future__ import annotations

import ctypes
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

REPO_SRC = Path(__file__).resolve().parents[3] / "src"
if REPO_SRC.is_dir() and str(REPO_SRC) not in sys.path:
    sys.path.insert(0, str(REPO_SRC))

from runtime.transport.camera_shm import (
    FrameChanged,
    FrameCorrupt,
    FrameNotReady,
    FrameSnapshot,
    FrameStale,
    ShmFrameReader,
    ShmUnavailable,
)


def _child_setup() -> None:
    ctypes.CDLL("libc.so.6").prctl(1, signal.SIGTERM)


def _pix_fmt_for_encoding(encoding: str) -> str:
    if encoding == "rgb8":
        return "rgb24"
    if encoding == "bgr8":
        return "bgr24"
    if encoding == "nv12":
        return "nv12"
    raise ValueError(f"Unsupported color SHM encoding for MPEG-TS stream: {encoding!r}")


def _packed_rgb_bytes(frame: FrameSnapshot) -> bytes:
    if frame.encoding == "nv12":
        row_bytes = frame.width
        row_count = frame.height * 3 // 2
    else:
        row_bytes = frame.width * 3
        row_count = frame.height
    if frame.stride == row_bytes:
        return frame.payload[: row_count * row_bytes]
    mv = memoryview(frame.payload)
    return b"".join(
        mv[row * frame.stride : row * frame.stride + row_bytes]
        for row in range(row_count)
    )


def _wait_first_frame(reader: ShmFrameReader, timeout_s: float = 10.0) -> FrameSnapshot:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            frame = reader.read_latest()
        except (ShmUnavailable, FrameNotReady, FrameChanged, FrameStale, FrameCorrupt, ValueError):
            time.sleep(0.05)
            continue
        if frame is not None:
            return frame
        time.sleep(0.01)
    raise RuntimeError(f"Timed out waiting for color SHM frame at {reader.path}")


def main() -> int:
    shm_raw = os.environ.get("LINGTU_CAMERA_COLOR_SHM", "/dev/shm/lingtu_camera_color").strip()
    shm_path = shm_raw if shm_raw.startswith("/dev/shm/") else f"/dev/shm/{shm_raw.lstrip('/')}"
    fps = max(1, int(os.environ.get("LINGTU_GO2RTC_FPS", "30") or "30"))
    bitrate = os.environ.get("LINGTU_GO2RTC_BITRATE", "1200k").strip() or "1200k"

    reader = ShmFrameReader(shm_path, max_age_s=2.0)
    stop_requested = False
    enc: subprocess.Popen[bytes] | None = None

    def _stop(_sig=None, _frame=None) -> None:
        nonlocal stop_requested
        stop_requested = True
        if enc is not None and enc.poll() is None:
            enc.terminate()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)

    try:
        first = _wait_first_frame(reader)
        pix_fmt = _pix_fmt_for_encoding(first.encoding)
        enc = subprocess.Popen(
            [
                "/usr/bin/ffmpeg",
                "-hide_banner", "-loglevel", "error",
                "-f", "rawvideo", "-pix_fmt", pix_fmt,
                "-s", f"{first.width}x{first.height}",
                "-framerate", str(fps),
                "-i", "pipe:0",
                "-an",
                "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency",
                "-profile:v", "baseline", "-pix_fmt", "yuv420p",
                "-g", "15", "-bf", "0", "-b:v", bitrate,
                "-f", "mpegts", "pipe:1",
            ],
            stdin=subprocess.PIPE,
            stdout=sys.stdout.buffer,
            preexec_fn=_child_setup,
        )
        assert enc.stdin is not None
        last_bytes = _packed_rgb_bytes(first)
        enc.stdin.write(last_bytes)
        enc.stdin.flush()
        last_write = time.monotonic()

        while not stop_requested and enc.poll() is None:
            frame = None
            try:
                frame = reader.read_latest()
            except (ShmUnavailable, FrameNotReady, FrameChanged, FrameStale, FrameCorrupt, ValueError):
                time.sleep(0.02)
                continue
            now = time.monotonic()
            if frame is not None and frame.width == first.width and frame.height == first.height and frame.encoding == first.encoding:
                last_bytes = _packed_rgb_bytes(frame)
                enc.stdin.write(last_bytes)
                enc.stdin.flush()
                last_write = now
            else:
                if now - last_write >= 0.15:
                    enc.stdin.write(last_bytes)
                    enc.stdin.flush()
                    last_write = now
                time.sleep(0.005)
        return 0 if stop_requested else int(enc.poll() or 0)
    except BrokenPipeError:
        return 0
    finally:
        reader.close()
        if enc is not None and enc.poll() is None:
            enc.terminate()
            try:
                enc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                enc.kill()
                enc.wait()


if __name__ == "__main__":
    raise SystemExit(main())
