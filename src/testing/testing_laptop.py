import argparse
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import torch
from ultralytics import YOLO

# --- config -----------------------------------------------------------------
SCRIPT_DIR = Path(__file__).resolve().parent
WEIGHTS = "models/test_4_improvement_v3_4_6_bgmix.pt"   # replace <name> with the folder name  # a .pt file, or a *_ncnn_model folder on the Pi
CONF = 0.6                           # min confidence to count a sign (classifier: softmax score)
SMOOTH = 4                           # same sign for N frames before a command fires
IMGSZ = 320                          # inference size (use the same value you exported the NCNN model with)

# robot output (Raspberry Pi -> Arduino over USB serial). Leave SERIAL_PORT = None to test without a robot.
SERIAL_PORT = None                   # e.g. "/dev/ttyACM0" or "/dev/ttyUSB0"; or pass --serial on the command line
BAUD = 115200
HEARTBEAT = 0.2                      # resend the current command this often, so the Arduino failsafe (500 ms) stays fed
HOLD_SEC = 2.0                       # keep sending a command this long after the sign was last confirmed, then send S (stop)

# camera source: a number = USB webcam, or a stream URL from a phone app
DEVICE = 0 if torch.cuda.is_available() else "cpu"   # 0 = first NVIDIA GPU; the Pi has none, so "cpu"
SOURCE = 0
ROTATE = 0                           # 0, 90, 180 or 270 (clockwise). Key r cycles it.
CAM_W, CAM_H = 1280, 720             # camera request. A 4K camera is too heavy for a Pi, use 1280x720 or 640x480
MAX_WIDTH = 1280                     # bigger frames are shrunk to this width
NONE = "none"                        # the "no command sign" class of the classifier

# class name -> command letter sent to the Arduino (S = stop, N = no entry, which the Arduino treats as stop)
CMD = {
    "stop": "S",
    "no_left_turn": "L", "turn_left": "L",
    "no_right_turn": "R", "turn_right": "R",
    "go_ahead": "F",
    "no_entry": "N",
}

# multi-sign scan (classifier only)
SCALES = (1.0, 0.7, 0.5)
OVERLAP = 0.5
NMS_IOU = 0.3

WIN = "test (q quit, f fullscreen, m scan/centre, r rotate)"
# -----------------------------------------------------------------------------

model = None
IMG = IMGSZ


def put(img, text, org, color, scale=1.0):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 5)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2)


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union else 0.0


def nms(hits):
    """hits: list of (name, conf, (x1, y1, x2, y2)). Keep the best box per sign, per class."""
    keep = []
    for h in sorted(hits, key=lambda t: -t[1]):
        if all(h[0] != k[0] or iou(h[2], k[2]) < NMS_IOU for k in keep):
            keep.append(h)
    return keep


def make_windows(w, h):
    """Square windows (x1, y1, x2, y2) covering the frame at every scale."""
    wins = []
    for sc in SCALES:
        s = max(32, int(min(w, h) * sc))
        step = max(1, int(s * (1 - OVERLAP)))
        xs = list(range(0, w - s + 1, step))
        ys = list(range(0, h - s + 1, step))
        if xs[-1] != w - s:
            xs.append(w - s)
        if ys[-1] != h - s:
            ys.append(h - s)
        wins += [(x, y, x + s, y + s) for y in ys for x in xs]
    return wins


def draw_hits(img, hits):
    for name, p, (x1, y1, x2, y2) in hits:
        color = (0, 255, 0) if name in CMD else (0, 165, 255)
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 3)
        put(img, f"{name} {p:.2f}" + (f" -> {CMD[name]}" if name in CMD else ""),
            (x1 + 6, max(y1 + 28, 28)), color, 0.8)


def detect(frame, draw=True):
    """Detector weights: real boxes on the full frame, any number of signs."""
    r = model.predict(frame, imgsz=IMG, conf=CONF, device=DEVICE, verbose=False)[0]
    hits = [(model.names[int(b.cls[0])], float(b.conf[0]), tuple(int(v) for v in b.xyxy[0]))
            for b in r.boxes]
    if not draw:
        return None, hits
    out = frame.copy()
    draw_hits(out, hits)
    return out, hits


def classify_scan(frame, draw=True):
    """Classifier weights, multi-sign: run the classifier on all windows, keep confident non-none ones."""
    h, w = frame.shape[:2]
    wins = make_windows(w, h)
    results = model.predict([frame[y1:y2, x1:x2] for x1, y1, x2, y2 in wins],
                            imgsz=IMG, device=DEVICE, verbose=False)
    hits = []
    for box, r in zip(wins, results):
        probs = r.probs.data.cpu().numpy()
        top = int(np.argmax(probs))
        name, p = model.names[top], float(probs[top])
        if name != NONE and p >= CONF:
            hits.append((name, p, box))
    hits = nms(hits)
    if not draw:
        return None, hits
    out = frame.copy()
    draw_hits(out, hits)
    put(out, f"scan: {len(wins)} windows", (20, 90), (200, 200, 200), 0.7)
    return out, hits


def classify_centre(frame, draw=True):
    """Classifier weights, single sign: centre square only, with a bar per class."""
    h, w = frame.shape[:2]
    s = min(h, w)
    x0 = (w - s) // 2
    probs = model.predict(frame[:s, x0:x0 + s], imgsz=IMG, device=DEVICE, verbose=False)[0].probs.data.cpu().numpy()
    top = int(np.argmax(probs))
    name, p = model.names[top], float(probs[top])
    hits = [(name, p, (x0, 0, x0 + s, s))] if (name != NONE and p >= CONF) else []
    if not draw:
        return None, hits
    out = frame.copy()
    cv2.rectangle(out, (x0, 0), (x0 + s - 1, s - 1), (255, 255, 255), 2)
    for i, pr in enumerate(probs):
        y = 120 + i * 34
        cv2.rectangle(out, (20, y), (20 + int(300 * float(pr)), y + 22), (0, 200, 255), -1)
        cv2.putText(out, f"{model.names[i]} {float(pr):.2f}", (330, y + 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return out, hits


def pick_command_sign(hits):
    """Several signs in view: the robot follows the largest command sign (the closest one)."""
    cands = [h for h in hits if h[0] in CMD]
    if not cands:
        return None
    return max(cands, key=lambda h: (h[2][2] - h[2][0]) * (h[2][3] - h[2][1]))


ROT_CODE = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def prepare(frame, rotate):
    """Rotate (phone held upright) and shrink big frames."""
    if rotate in ROT_CODE:
        frame = cv2.rotate(frame, ROT_CODE[rotate])
    h, w = frame.shape[:2]
    if w > MAX_WIDTH:
        frame = cv2.resize(frame, (MAX_WIDTH, int(h * MAX_WIDTH / w)), interpolation=cv2.INTER_AREA)
    return frame


class Robot:
    """Sends one letter (F, L, R, S, N) to the Arduino over USB serial. Without a port it only prints."""

    def __init__(self, port):
        self.ser = None
        self.last_sent, self.t_sent = None, 0.0
        if port:
            import serial                       # pip install pyserial
            self.ser = serial.Serial(port, BAUD, timeout=0.01)
            time.sleep(2.0)                     # the Arduino resets when the port opens
            print("Robot serial:", port, "@", BAUD)
        else:
            print("No --serial given: dry run, commands are only printed.")

    def send(self, letter):
        now = time.time()
        if letter != self.last_sent or now - self.t_sent >= HEARTBEAT:
            if self.ser:
                self.ser.write(letter.encode())
            self.last_sent, self.t_sent = letter, now

    def close(self):
        if self.ser:
            try:
                self.ser.write(b"S")
                self.ser.close()
            except Exception:
                pass


class Stream:
    """Reads the camera in a background thread and always hands out the NEWEST frame."""

    def __init__(self, cap):
        self.cap = cap
        self.frame, self.new, self.alive = None, False, True
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        fails = 0
        while self.alive:
            ok, f = self.cap.read()
            if not ok:
                fails += 1
                if fails > 50:
                    self.alive = False
                time.sleep(0.05)
                continue
            fails = 0
            with self.lock:
                self.frame, self.new = f, True

    def read(self, timeout=5.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if self.new:
                    self.new = False
                    return True, self.frame
            if not self.alive:
                break
            time.sleep(0.003)
        return False, None

    def release(self):
        self.alive = False
        time.sleep(0.1)
        self.cap.release()


class LocalCam:
    def __init__(self, cap):
        self.cap = cap

    def read(self):
        return self.cap.read()

    def release(self):
        self.cap.release()


def camera_backends():
    if sys.platform == "win32":
        return [cv2.CAP_DSHOW, cv2.CAP_MSMF]
    if sys.platform.startswith("linux"):
        return [cv2.CAP_V4L2, cv2.CAP_ANY]      # Raspberry Pi OS
    return [cv2.CAP_ANY]


def open_source(src, cam_w, cam_h):
    """Open a webcam index or a stream URL. Returns an object with read() / release()."""
    if isinstance(src, str) and "://" in src:
        cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG)
        if not cap.isOpened():
            raise RuntimeError(f"Could not open stream {src}\n"
                               "- both devices must be on the same Wi-Fi and the stream app must be running\n"
                               "- open the same URL in a browser first to check it works")
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return Stream(cap)
    index = int(src)
    for be in camera_backends():
        cap = cv2.VideoCapture(index, be)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # raw frames are far too heavy over USB
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, cam_w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cam_h)
            cap.set(cv2.CAP_PROP_FPS, 30)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            for _ in range(10):          # warm up, first frames can be black
                cap.read()
            print("Camera gives:", int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), "x",
                  int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)), "@", cap.get(cv2.CAP_PROP_FPS))
            return LocalCam(cap)
        cap.release()
    raise RuntimeError(f"Camera {index} did not open - close other apps using it, or try another index "
                       "(python testing.py --list shows which ones work)")


def list_cameras(n=6):
    for i in range(n):
        for be in camera_backends():
            cap = cv2.VideoCapture(i, be)
            ok = cap.isOpened() and cap.read()[0]
            cap.release()
            if ok:
                print(f"camera index {i}: works")
                break
        else:
            print(f"camera index {i}: no")


def resolve_weights(arg):
    p = Path(arg)
    if p.is_absolute():
        return p
    for base in (Path.cwd(), SCRIPT_DIR, SCRIPT_DIR.parent, SCRIPT_DIR.parents[1] if len(SCRIPT_DIR.parents) > 1 else SCRIPT_DIR):
        if (base / p).exists():
            return base / p
    return p


def main():
    global model, IMG
    ap = argparse.ArgumentParser()
    ap.add_argument("source", nargs="?", default=None,
                    help="webcam index or stream URL (default: SOURCE in the file)")
    ap.add_argument("--weights", default=WEIGHTS,
                    help="a .pt file, or an exported *_ncnn_model folder (default: WEIGHTS in the file)")
    ap.add_argument("--task", default="detect", choices=["detect", "classify"],
                    help="only used for exported folders (NCNN/ONNX); .pt files know their own task")
    ap.add_argument("--imgsz", type=int, default=IMGSZ, help="inference size, same as the export size")
    ap.add_argument("--serial", default=SERIAL_PORT, help='Arduino port, e.g. /dev/ttyACM0 (omit = dry run)')
    ap.add_argument("--headless", action="store_true", help="no window (use this on the robot)")
    ap.add_argument("--cam-size", default=f"{CAM_W}x{CAM_H}", help="camera request, e.g. 1280x720 or 640x480")
    ap.add_argument("--rotate", type=int, default=None, choices=[0, 90, 180, 270])
    ap.add_argument("--list", action="store_true", help="show which webcam indexes work and exit")
    args = ap.parse_args()
    if args.list:
        list_cameras()
        return

    IMG = args.imgsz
    cam_w, cam_h = (int(v) for v in args.cam_size.lower().split("x"))
    src = args.source if args.source is not None else SOURCE
    rotate = ROTATE if args.rotate is None else args.rotate
    weights = resolve_weights(args.weights)
    if not weights.exists():
        raise FileNotFoundError(f"Model weights not found: {weights}. Use --weights with a .pt file or a *_ncnn_model folder.")
    print("Using weights:", weights)
    device_name = torch.cuda.get_device_name(0) if DEVICE != "cpu" else "CPU"
    print("Running on:", device_name, "| imgsz", IMG)

    model = YOLO(str(weights)) if weights.suffix == ".pt" else YOLO(str(weights), task=args.task)
    is_cls = model.task == "classify"
    print("Task:", model.task, "| classes:", model.names)
    unknown = [c for c in CMD if c not in model.names.values()]
    if len(unknown) == len(CMD):
        print("WARNING: none of the CMD class names exist in this model - no command will ever fire")

    robot = Robot(args.serial)
    cap = open_source(src, cam_w, cam_h)
    print("Camera source:", src)

    headless = args.headless
    fullscreen = True
    if not headless:
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        cv2.setWindowProperty(WIN, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    scan = True                          # classifier: True = multi-sign scan, False = centre square

    hist = deque(maxlen=SMOOTH)
    active = None                        # command letter currently held
    t_conf = 0.0                         # time the active command was last confirmed by the camera
    printed = None
    t_prev = time.perf_counter()
    recent = deque(maxlen=30)
    total_time, frames, seen = 0.0, 0, 0

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("No frame from the camera (stream lost?)")
                break
            frame = prepare(frame, rotate)
            fn = detect if not is_cls else (classify_scan if scan else classify_centre)
            out, hits = fn(frame, draw=not headless)

            target = pick_command_sign(hits)
            label = target[0] if target else None
            hist.append(label)
            if len(hist) == hist.maxlen:
                if hist[0] in CMD and len(set(hist)) == 1:
                    active, t_conf = CMD[hist[0]], time.time()      # confirmed again this frame
                    if active != printed:
                        printed = active
                        print("CMD", active, f"({hist[0]}, {len(hits)} sign(s) in view)")
                elif all(h is None for h in hist):
                    printed = None       # sign gone -> the next sign can print/trigger again

            # what goes to the robot: the held command while it is fresh, otherwise stop
            if active and time.time() - t_conf <= HOLD_SEC:
                robot.send("S" if active == "N" else active)
            else:
                active = None
                robot.send("S")

            now = time.perf_counter()
            dt, t_prev = max(now - t_prev, 1e-6), now
            recent.append(dt)
            fps = len(recent) / sum(recent)
            seen += 1
            if seen > 10:                    # skip the slow warm-up frames
                total_time, frames = total_time + dt, frames + 1

            if headless:
                if seen % 60 == 0:
                    print(f"fps {fps:.1f} | following: {label or '-'} | cmd: {active}")
                continue

            put(out, f"signs: {len(hits)}   following: {label or '-'}   fps {fps:.0f}", (20, 35), (255, 255, 255), 0.9)
            put(out, f"cmd: {active}", (20, 65), (0, 255, 0) if active else (180, 180, 180), 0.8)
            cv2.imshow(WIN, out)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("r"):
                rotate = (rotate + 90) % 360
                hist.clear()
            elif key == ord("m"):
                scan = not scan
                hist.clear()
            elif key == ord("f"):
                fullscreen = not fullscreen
                cv2.setWindowProperty(WIN, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()
        if frames:
            print(f"Average FPS: {frames / total_time:.1f} over {frames} frames on {device_name} "
                  f"(CONF={CONF}, SMOOTH={SMOOTH}, imgsz={IMG})")
        cap.release()
        if not headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()