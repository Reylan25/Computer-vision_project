#!/usr/bin/env python3
"""Run the five-class traffic-sign robot controller on a Raspberry Pi."""

from __future__ import annotations

import argparse
import os
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from threading import Event, Lock, Thread
from typing import Iterable

from arduino_link import ArduinoLink, DEFAULT_TURN_MAP, TURN_MAPS


HERE = Path(__file__).resolve().parent
DEFAULT_MODEL = HERE / "model" / "test_4_improvement_v3_4_6_bgmix_ncnn_model"
MIN_AREA = 0.05
STABLE_FRAMES = 3
NO_ENTRY_FRAMES = 3
NO_ENTRY_WINDOW = 5
NO_ENTRY_LOCK_CONFIDENCE = 0.80
MOTION_CONFIDENCE = 0.65
STOP_CONFIDENCE = 0.45
COOLDOWN_SEC = 0.5
CAMERA_TIMEOUT_SEC = 1.0
INFERENCE_TIMEOUT_SEC = 2.0
MOTION = {"go_ahead": "F", "turn_left": "L", "turn_right": "R"}
REQUIRED_CLASSES = set(MOTION) | {"stop", "no_entry"}


def configure_worker() -> None:
    """Limit only the inference worker; NCNN sizes its pool at model load."""
    if hasattr(os, "sched_setaffinity"):
        try:
            allowed = sorted(os.sched_getaffinity(0))
            os.sched_setaffinity(0, allowed[-2:])
        except OSError as error:
            print(f"Using default CPU scheduling: {error}", flush=True)


@dataclass(frozen=True)
class Hit:
    label: str
    confidence: float
    area: float  # Bounding box area as a fraction of the original frame.


class CommandPolicy:
    """Wait for Go, approach, stop to confirm, pivot, then check the new view."""

    def __init__(self, initial: str = "I", min_area: float = MIN_AREA) -> None:
        self.state = initial
        self.min_area = min_area
        self.candidate = None
        self.count = 0
        self.cooldown_until = 0.0
        self.last_turn = None
        self.absent_frames = 0
        self.no_entry_count = 0
        self.no_entry_samples = 0
        self.no_entry_interrupted = False

    @property
    def progress(self) -> str:
        if self.no_entry_samples:
            return f"no_entry {self.no_entry_count}/{NO_ENTRY_FRAMES}"
        if self.candidate and MOTION[self.candidate] != self.state:
            return f"{self.candidate} {self.count}/{STABLE_FRAMES}"
        return ""

    def _transition(self, command: str) -> str | None:
        self.candidate = None
        self.count = 0
        if command == self.state:
            return None
        self.state = command
        return command

    def turn_complete(self, now: float) -> None:
        if self.state not in ("L", "R"):
            raise RuntimeError("No turn in progress")
        self.cooldown_until = now + COOLDOWN_SEC
        self.state = "D"  # Stopped until the camera supplies a post-turn view.

    def update(self, hits: Iterable[Hit], now: float, *, fresh: bool = True) -> str | None:
        if self.state == "N" or self.no_entry_interrupted:
            return None
        close = [hit for hit in hits if hit.area >= self.min_area]
        visible = {hit.label for hit in close if hit.confidence >= STOP_CONFIDENCE}
        if "no_entry" in visible:
            # Stop even on weak evidence. Count at most one strong detection
            # per frame, and never let a weak frame bridge two strong runs.
            self.no_entry_samples += 1
            strong = any(h.label == "no_entry" and h.confidence >= NO_ENTRY_LOCK_CONFIDENCE
                         for h in close)
            self.no_entry_count = self.no_entry_count + 1 if strong else 0
            if self.no_entry_count >= NO_ENTRY_FRAMES:
                return self._transition("N")
            remaining = NO_ENTRY_WINDOW - self.no_entry_samples
            if self.no_entry_count + remaining < NO_ENTRY_FRAMES:
                self.no_entry_interrupted = True
            return self._transition("S")
        if self.no_entry_samples:
            # End this run stopped, even if a Go Ahead replaced the sign.
            self.no_entry_interrupted = True
            return None
        if "stop" in visible:
            return self._transition("S")
        # In-flight predictions still have authority to stop, never to restart.
        if self.state in ("L", "R") or not fresh:
            return None
        if self.state == "D":
            return self._transition("F")

        # A sign still visible after the cooldown is the same encounter.
        if self.last_turn:
            if self.last_turn in visible:
                self.absent_frames = 0
            else:
                self.absent_frames += 1
                if self.absent_frames >= STABLE_FRAMES:
                    self.last_turn = None

        choices = (
            hit for hit in close
            if hit.label in MOTION and hit.confidence >= MOTION_CONFIDENCE
            and (hit.label == "go_ahead" or (
                self.state in ("F", "B") and now >= self.cooldown_until
                and hit.label != self.last_turn
            ))
        )
        # A slightly larger, weak turn box should not beat a clear Go sign.
        best = max(choices, key=lambda hit: (hit.area * hit.confidence, hit.confidence), default=None)
        label = best.label if best else None
        if label == "go_ahead" and self.state == "F":
            label = None
        if label != self.candidate:
            self.candidate = label
            self.count = 0
        if label is None:
            return None
        self.count += 1
        if self.state == "F" and MOTION[label] in ("L", "R"):
            # Cut power on the first sighting, retaining this vote. If the sign
            # disappears, stay idle until a fresh motion command is confirmed.
            self.state = "B"
            return "B"
        if self.count < STABLE_FRAMES:
            return None
        if MOTION[label] in ("L", "R"):
            self.last_turn = label
            self.absent_frames = 0
        return self._transition(MOTION[label])


class LatestCamera:
    """Continuously drain the capture backend into a single frame slot."""

    def __init__(self, capture) -> None:
        self.capture = capture
        self.lock = Lock()
        self.stop = Event()
        self.frame = None
        self.discard = 0
        self.last_read = time.monotonic()
        self.thread = Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self) -> None:
        try:
            while not self.stop.is_set():
                ok, frame = self.capture.read()
                if not ok:
                    break
                with self.lock:
                    self.last_read = time.monotonic()
                    if self.discard:
                        self.discard -= 1
                    else:
                        self.frame = frame
        finally:
            self.stop.set()
            self.capture.release()

    def clear(self) -> None:
        with self.lock:
            self.frame = None
            self.discard = 2  # Discard an in-flight read and the one-frame driver queue.

    def check(self) -> None:
        if self.stop.is_set() or time.monotonic() - self.last_read > CAMERA_TIMEOUT_SEC:
            raise RuntimeError("Camera lost or stalled")

    def take(self):
        with self.lock:
            frame, self.frame = self.frame, None
            return frame

    def close(self) -> None:
        self.stop.set()
        self.thread.join(timeout=CAMERA_TIMEOUT_SEC)


def detections_from_result(result, names) -> list[Hit]:
    if result.boxes is None:
        return []
    height, width = result.orig_shape
    hits = []
    for box in result.boxes:
        label = names[int(box.cls[0])]
        x1, y1, x2, y2 = (float(value) for value in box.xyxy[0])
        area = max(0, x2 - x1) * max(0, y2 - y1) / (width * height)
        hits.append(Hit(label, float(box.conf[0]), area))
    return hits


def detection_status(policy: CommandPolicy, hits: list[Hit], elapsed: float) -> str:
    details = []
    for hit in hits[:3]:
        text = f"{hit.label} {hit.confidence:.1%} confidence, {hit.area:.1%} area"
        if hit.area < policy.min_area:
            text += f" (too small: need {policy.min_area:.1%})"
        elif hit.label in MOTION and hit.confidence < MOTION_CONFIDENCE:
            text += f" (need {MOTION_CONFIDENCE:.0%} confidence)"
        details.append(text)
    parts = [f"AI {elapsed * 1000:.0f} ms", "; ".join(details) or "No sign detected"]
    if policy.progress:
        parts.append(policy.progress)
    if policy.no_entry_interrupted:
        parts.append("No Entry unconfirmed; stopped")
    elif policy.state == "S" and policy.no_entry_samples:
        parts.append(f"Stopped; confirming No Entry requires {NO_ENTRY_FRAMES} consecutive "
                     f"frames at ≥{NO_ENTRY_LOCK_CONFIDENCE:.0%}")
    elif policy.state == "S":
        parts.append("Hinto: waiting for Go Ahead")
    elif policy.state == "I":
        parts.append("Idle: waiting for Go Ahead")
    elif policy.state == "B":
        parts.append("Stopped: confirm a turn or show Go Ahead")
    elif policy.state == "D":
        parts.append("Stopped: checking the new view")
    elif policy.state in ("L", "R"):
        parts.append("Turning: watching for stop signs")
    else:
        parts.append(f"State: {policy.state}")
    return " | ".join(parts)


def run(robot, policy, camera, model, names, worker, args) -> None:
    pending = None
    last_report = None
    last_report_at = 0.0
    window = "4WD sign control"
    if not args.headless:
        import cv2

        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    while True:
        camera.check()
        if not args.headless and cv2.waitKey(1) & 0xFF == ord("q"):
            return
        if robot.service(policy.state):
            policy.turn_complete(time.monotonic())
            camera.clear()
            if pending is not None:
                fresh = False
            print("Pivot complete; checking a fresh frame before moving.", flush=True)

        # Keep the serial watchdog and camera checks live during CPU inference.
        # Never queue another prediction behind the current one.
        if pending is None:
            frame = camera.take()
            if frame is not None:
                started = time.monotonic()
                fresh = True
                pending = worker.submit(model.predict, frame, imgsz=args.imgsz,
                                        conf=STOP_CONFIDENCE, device="cpu", verbose=False)
        if pending is not None and time.monotonic() - started > INFERENCE_TIMEOUT_SEC:
            raise TimeoutError("Vision inference stalled")
        if pending is None or not pending.done():
            time.sleep(0.01)
            continue

        result = pending.result()[0]
        pending = None
        hits = detections_from_result(result, names)
        finished = time.monotonic()
        command = policy.update(hits, finished, fresh=fresh)
        if command:
            robot.send(command)
            camera.clear()
        # Send control commands first. Report new signs and confirmation progress
        # immediately, and refresh unchanged results once per second.
        report = (policy.state, policy.progress,
                  tuple((h.label, h.area >= policy.min_area, h.confidence >= MOTION_CONFIDENCE)
                        for h in hits[:3]))
        if command or report != last_report or finished - last_report_at >= 1.0:
            print(detection_status(policy, hits, finished - started), flush=True)
            last_report, last_report_at = report, finished
        if policy.no_entry_interrupted or command == "N":
            result = "No Entry confirmed" if command == "N" else "No Entry not confirmed"
            if robot.serial is None:
                print(f"Dry run: {result}. Ending simulation.", flush=True)
            else:
                print(f"{result}. Motors stopped. Check the course, restart the controller "
                      "and show Go Ahead when safe to release Hinto.", flush=True)
            return
        if not args.headless:
            display = result.plot()
            status = f"State: {policy.state}  AI: {(finished - started) * 1000:.0f} ms"
            if policy.progress:
                status += f"  {policy.progress}"
            cv2.putText(display, status, (20, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            summary = ", ".join(f"{h.label}:{h.area:.1%}" for h in hits)
            cv2.putText(display, summary[:110], (20, 70),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
            cv2.imshow(window, display)


def calibrate(robot, action: str) -> None:
    """One Uno-timed maneuver without camera or automatic resumption."""
    try:
        initial = robot.start()
        if initial != "I":
            raise SystemExit(f"Calibration cancelled: Arduino stop lock {initial} is active.")
        robot.send(action)
        while not robot.service(action):
            time.sleep(0.01)
        print("Calibration complete; stopped. Check distance or angle against the floor markings.")
    finally:
        robot.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Five-class 4WD robot controller for Raspberry Pi 4")
    parser.add_argument("--weights", type=Path, default=DEFAULT_MODEL,
                        help="Ultralytics NCNN model folder (default: bundled model)")
    parser.add_argument("--source", default="0",
                        help="OpenCV camera index or live stream URL (default: USB camera 0)")
    parser.add_argument("--serial", default=None,
                        help="Arduino USB serial port, e.g. /dev/ttyACM0; omit for dry run")
    parser.add_argument("--turn-map", choices=TURN_MAPS, default=DEFAULT_TURN_MAP,
                        help="turn command mapping for both sign control and motor tests (default: %(default)s)")
    parser.add_argument("--headless", action="store_true", help="run without an OpenCV display window")
    # Older launch commands still work. There is only one driving behavior.
    parser.add_argument("--precision", action="store_true", help=argparse.SUPPRESS)
    tests = parser.add_mutually_exclusive_group()
    tests.add_argument("--test-turn", choices=("left", "right"),
                       help="one calibration pivot without camera, then stop; --serial enables motors")
    tests.add_argument("--test-forward", action="store_true",
                       help="one second forward without camera, then stop; --serial enables motors")
    parser.add_argument("--imgsz", type=int, default=320, help="inference size; bundled model uses 320")
    parser.add_argument("--min-area", type=float, default=MIN_AREA,
                        help="minimum sign box fraction of frame area (default: 0.05)")
    args = parser.parse_args()
    if args.test_turn or args.test_forward:
        action = "T" if args.test_forward else {"left": "L", "right": "R"}[args.test_turn]
        calibrate(ArduinoLink(args.serial, turn_map=args.turn_map), action)
        return
    if not 0 < args.min_area <= 1:
        parser.error("--min-area must be greater than zero and at most 1")
    if not args.weights.exists():
        raise FileNotFoundError(f"Model folder not found: {args.weights}")

    print("Loading sign detector on CPU...", flush=True)
    # Let idle OpenMP threads sleep while the Pi handles capture and serial I/O.
    os.environ.setdefault("OMP_WAIT_POLICY", "PASSIVE")
    import cv2
    from ultralytics import YOLO

    model = YOLO(str(args.weights), task="detect")
    names = model.names
    missing = REQUIRED_CLASSES - set(names.values() if isinstance(names, dict) else names)
    if missing:
        raise RuntimeError(f"Model is missing expected classes: {', '.join(sorted(missing))}")

    camera = None
    with ThreadPoolExecutor(max_workers=1, initializer=configure_worker) as worker:
        if args.serial:
            print(f"Connecting to {args.serial}; waiting for Uno startup...", flush=True)
        robot = ArduinoLink(args.serial, turn_map=args.turn_map)
        try:
            initial = robot.start()
            if initial == "N":
                print("Uno blocked startup. Disconnect motor power and check for old "
                      "firmware or an EEPROM fault. See README.md → Link and recovery.")
                return
            policy = CommandPolicy(initial, args.min_area)
            source = int(args.source) if args.source.isdecimal() else args.source
            capture = cv2.VideoCapture(source)
            if not capture.isOpened():
                raise RuntimeError(f"Could not open camera/stream source: {args.source}")
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            camera = LatestCamera(capture)
            print(f"Camera: {args.source}; state: {initial}; minimum area: {args.min_area:.1%}",
                  flush=True)
            run(robot, policy, camera, model, names, worker, args)
        except KeyboardInterrupt:
            print("Stopping on keyboard interrupt.")
        finally:
            try:
                robot.close()
            finally:
                if camera is not None:
                    camera.close()
                if not args.headless:
                    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
