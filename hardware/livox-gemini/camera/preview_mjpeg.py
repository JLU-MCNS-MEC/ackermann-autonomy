#!/usr/bin/env python3
"""Preview the Gemini Pro native 1080p MJPEG color stream."""

from collections import deque
import fcntl
import os
from pathlib import Path
import signal
import time

import cv2


WIDTH, HEIGHT, FPS = 1920, 1080, 30
TITLE = "Gemini Pro - 1080p MJPEG"


def color_device():
    for path in sorted(Path("/dev/v4l/by-id").glob("*-video-index0")):
        name = path.resolve().name
        device = (Path("/sys/class/video4linux") / name / "device").resolve()
        for parent in (device, *device.parents):
            vendor, product = parent / "idVendor", parent / "idProduct"
            if vendor.is_file() and product.is_file() and (
                    vendor.read_text().strip(), product.read_text().strip()) == ("2bc5", "0511"):
                return str(path)
    raise RuntimeError("Gemini Pro color device is unavailable.")


def display():
    device = color_device()
    cv2.setNumThreads(1)
    stream = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not stream.isOpened():
        raise RuntimeError(f"Cannot open {device}.")
    stopping = False
    window_open = False

    def finish(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, finish)
    signal.signal(signal.SIGINT, finish)
    try:
        mjpeg = cv2.VideoWriter_fourcc(*"MJPG")
        stream.set(cv2.CAP_PROP_FOURCC, mjpeg)
        stream.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        stream.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        stream.set(cv2.CAP_PROP_FPS, FPS)
        stream.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        actual = (int(stream.get(cv2.CAP_PROP_FRAME_WIDTH)), int(stream.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                  int(stream.get(cv2.CAP_PROP_FOURCC)))
        if actual != (WIDTH, HEIGHT, mjpeg):
            raise RuntimeError(f"Expected 1920x1080 MJPEG, camera returned {actual}.")
        cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | cv2.WINDOW_GUI_NORMAL)
        window_open = True
        cv2.resizeWindow(TITLE, 1120, 630)
        print(f"Camera running at {actual[0]}x{actual[1]} MJPEG, request {FPS} FPS.", flush=True)
        failures = 0
        times = deque(maxlen=90)
        last_report = time.monotonic()
        report_number = 0
        while not stopping:
            ok, frame = stream.read()
            if ok:
                failures = 0
                if frame.shape[:2] != (HEIGHT, WIDTH):
                    raise RuntimeError(f"Unexpected MJPEG frame dimensions: {frame.shape}")
                cv2.imshow(TITLE, cv2.rotate(frame, cv2.ROTATE_180))
                stamp = time.monotonic()
                times.append(stamp)
                if len(times) > 15 and stamp - last_report >= 3:
                    hz = (len(times)-1)/(times[-1]-times[0])
                    cv2.setWindowTitle(TITLE, f"{TITLE} | {hz:.1f} FPS")
                    if report_number < 3:
                        print(f"Measured live color: {hz:.2f} FPS.", flush=True)
                    report_number += 1
                    last_report = stamp
            else:
                failures += 1
                if failures >= 10:
                    raise RuntimeError("The camera stopped providing color frames.")
            if cv2.waitKey(1) & 0xff in (27, ord("q")):
                break
            if cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        stream.release()
        if window_open:
            cv2.destroyAllWindows()


def main():
    runtime = Path(os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"))
    with (runtime / "fast-lio2-a4-capture.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError("The Gemini camera is already in use.") from error
        display()


if __name__ == "__main__":
    main()
