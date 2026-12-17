#!/usr/bin/env python3
"""
BRAINWAVE - colour ball sorter  (Raspberry Pi side)              restart_configure
==================================================================================
Project pipeline (team notebook, same steps as ball_sorter.ino):
  1  power reaches the Pi (power bank)
  2  this code starts automatically (systemd service "ball_sorter")
  3  it sends "START" -> the Arduino moves the conveyor (5 cm/s, never stops for a ball)
  5  "T,num" arrives = the IR saw ball number num
  6  the camera starts detecting straight away: trained YOLOv8 model + OpenCV
  7  pink -> door 0 (servo 1)   yellow -> door 1 (servo 2)   blue -> door 2 (servo 3)
  8  "C,num,door,name" is sent, e.g. "C,3,0,pink"
  9  the Arduino times the servo (distance / speed) and counts on the LCD (10)
 11  any other colour, damaged ball or not a ball -> door -1, no servo, undefined
 12  wait for the next ball

"Blue" on the LCD / in the notebook = the team's TURQUOISE balls: the model was trained
with turquoise for servo 3 and dark blue as a wrong ball (see BALL_DOORS to change it).

  python3 ball_sorter.py                  normal (the service does this)
  python3 ball_sorter.py --test-servos    swing servo 1, 2, 3 and exit
  python3 ball_sorter.py --test-image a.jpg
Stop the service before the manual commands:  sudo systemctl stop ball_sorter
"""
import argparse
import glob
import json
import logging
import os
import queue
import signal
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

import ball_mask

HERE = os.path.dirname(os.path.abspath(__file__))

# =====================================================================
# 1) MEASUREMENTS (notebook) - the SAME numbers as in ball_sorter.ino
# =====================================================================
BELT_SPEED_CM_S = 5.0
CONVEYOR_LENGTH_CM = 80.0                   # info
DIST_IR_TO_CAMERA_CM = 6.0                  # info: the model itself sees when the ball is there
DIST_IR_TO_SERVO_CM = (7.0, 30.0, 52.0)     # servo 1, 2, 3
ARM_REACH_ALONG_BELT_CM = 14.0
LATEST_AFTER_SHAFT_CM = ARM_REACH_ALONG_BELT_CM / 2


def decision_deadline_s(door):
    """Seconds after the IR until the Arduino calls an answer for this door TOOLATE."""
    return (DIST_IR_TO_SERVO_CM[door] + LATEST_AFTER_SHAFT_CM) / BELT_SPEED_CM_S


# =====================================================================
# 2) DETECTION
# =====================================================================
BALL_MODEL = os.path.join(HERE, "models", "ball_cls.onnx")     # our YOLOv8n-cls (11 classes)
BALL_DOORS = {"pink": 0, "yellow": 1, "turquoise": 2}          # every other class -> -1
MODEL_MIN_CONF = 0.60                       # less sure -> undefined (safer than a wrong box)
WATCH_FRAMES = 3                            # average the model over this many pictures
PINK_ANSWER_S = decision_deadline_s(0) - 0.5    # servo 1 is right after the camera: be quick
WATCH_MAX_S = 4.0                           # other colours have time; also covers a slower belt
PREV_BALL_CLEAR_S = 3.0                     # IR this soon after a ball: first let that ball leave

# a ball for a servo must have a round outline
ROUND_MIN_CIRCULARITY = 0.80
ROUND_MIN_AXIS_RATIO = 0.70
# second opinion: the colour measured on the ball itself (ball_mask.py)
COLOUR_VETO_SHARE = 0.75                    # clearly another colour -> undefined ...
COLOUR_VETO_BELOW_CONF = 0.95               # ... unless the model is this sure
COLOUR_RESCUE_SHARE = 0.80                  # model unsure, but a round ball of one clear colour
COLOUR_RESCUE_CIRC = 0.90

# only used if ball_cls.onnx cannot be loaded: the standard YOLOv8n finds "a ball"
YOLO_MODEL = os.path.join(HERE, "models", "yolov8n.onnx")
YOLO_INPUT, YOLO_CONF = 320, 0.25
YOLO_CLASSES = (32, 47, 49)                 # sports ball, apple, orange

# =====================================================================
# 3) CAMERA
# =====================================================================
FRAME_W, FRAME_H = 1920, 1080
# part of the picture with only the belt (left, top, right, bottom); roi.json replaces it
ROI = (0.33, 0.0, 0.885, 1.0)
ROI_FILE = os.path.join(HERE, "roi.json")
CAMERA_CONTROLS = {"brightness": 0, "contrast": 256, "saturation": 256, "gamma": 20, "gain": 4,
                   "sharpness": 128, "white_balance_temperature": 4500}
BELT_BRIGHTNESS = 50                        # exposure keeps the empty belt at this level
EXPOSURE_START, EXPOSURE_MIN, EXPOSURE_MAX = 17000, 300, 20000
CAMERA_STALE_S = 2.0                        # no picture for this long -> reopen the camera

# =====================================================================
# 4) OTHER
# =====================================================================
SERIAL_PORT = None                          # None = find /dev/ttyACM* or /dev/ttyUSB*
SERIAL_BAUD = 115200
VISION_WAIT_S = 25.0                        # start the belt after this even without a camera
SAVE_IMAGES = True
IMAGE_DIR = os.path.expanduser("~/ball_sorter_images")
IMAGE_KEEP = 300                            # oldest photos are deleted (SD card space)
WEB_PORT = 8080                             # live page http://<pi-ip>:8080 (0 = off)

log = logging.getLogger("sorter")
# The Pi has no clock battery: the time of day JUMPS when the internet time arrives.
# All timing uses this clock, which never jumps.
now = time.monotonic


# ------------------------------ camera -------------------------------
class Camera:
    """Always holds the newest picture. Finds the USB camera itself and opens it again
    when it freezes, is re-plugged or is plugged in later."""

    def __init__(self):
        self.lock = threading.Lock()
        self.frame, self.stamp = None, 0.0
        self.cap = self.device = None
        self.exposure = EXPOSURE_START
        self._ae_next, self._ae_off = 0.0, 0
        threading.Thread(target=self._loop, daemon=True).start()

    def ready(self):
        return self.frame is not None

    def _control(self, **controls):
        for k, v in controls.items():
            try:
                subprocess.run(["v4l2-ctl", "-d", self.device, "--set-ctrl", f"{k}={int(v)}"],
                               timeout=3, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except (OSError, subprocess.SubprocessError) as e:
                log.warning("camera control %s: %s", k, e)

    def _open(self):
        found = sorted(glob.glob("/dev/v4l/by-id/*-video-index0")) or sorted(glob.glob("/dev/video[0-3]"))
        for device in found:
            cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if cap.isOpened() and cap.read()[0]:
                self.cap, self.device = cap, device
                self._control(**CAMERA_CONTROLS)
                self._control(auto_exposure=1)
                self._control(exposure_time_absolute=self.exposure)
                log.info("camera %s %dx%d", device, cap.get(cv2.CAP_PROP_FRAME_WIDTH),
                         cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                return True
            cap.release()
        return False

    def _loop(self):
        warned, last_ok = False, 0.0
        while True:
            if self.cap is None:
                if not self._open():
                    if not warned:
                        log.warning("NO CAMERA - check its USB cable (trying again every 2 s)")
                    warned = True
                    time.sleep(2)
                    continue
                warned, last_ok = False, now()
            ok, frame = self.cap.read()
            if ok and frame is not None:
                last_ok = now()
                with self.lock:
                    self.frame, self.stamp = frame, last_ok
                self._auto_exposure(frame)
            else:
                time.sleep(0.05)
                if now() - last_ok > CAMERA_STALE_S:
                    log.warning("camera gives no pictures - opening it again")
                    self.cap.release()
                    self.cap = None

    def _auto_exposure(self, frame):
        """Keep the EMPTY belt at BELT_BRIGHTNESS. Slow on purpose: a passing ball must not
        change it, only a light change that stays."""
        if now() < self._ae_next:
            return
        self._ae_next = now() + 0.7
        x1, y1, x2, y2 = roi_box(frame)
        light = float(np.percentile(frame[y1:y2:16, x1:x2:16].mean(axis=2), 35))
        wrong = light / BELT_BRIGHTNESS
        self._ae_off = 0 if 0.80 < wrong < 1.25 else self._ae_off + 1
        if self._ae_off < 4:
            return
        self._ae_off = 2
        new = float(np.clip(self.exposure * np.clip(1 / max(wrong, 0.01), 0.6, 1.6), EXPOSURE_MIN, EXPOSURE_MAX))
        if abs(new - self.exposure) > 1:
            self.exposure = new
            self._control(exposure_time_absolute=new)
            log.info("exposure -> %d (belt %.0f, wanted %d)", new, light, BELT_BRIGHTNESS)

    def frame_after(self, t, timeout=0.5):
        """First picture taken after time t, or None (never an old, frozen one)."""
        end = now() + timeout
        while True:
            with self.lock:
                if self.frame is not None and self.stamp >= t:
                    return self.frame.copy()
            if now() >= end:
                return None
            time.sleep(0.004)


# ------------------------ belt area, white balance -------------------
def load_roi():
    global ROI
    try:
        with open(ROI_FILE) as f:
            v = [float(x) for x in json.load(f)]
        if len(v) == 4 and 0 <= v[0] < v[2] <= 1 and 0 <= v[1] < v[3] <= 1:
            ROI = tuple(v)
    except (OSError, ValueError, TypeError):
        pass


def save_roi(roi):
    global ROI
    with open(ROI_FILE, "w") as f:
        json.dump([round(float(v), 4) for v in roi], f)
    ROI = tuple(roi)
    log.info("ROI set to %s", roi)


def roi_box(frame):
    h, w = frame.shape[:2]
    x1, y1, x2, y2 = ROI
    return int(x1 * w), int(y1 * h), int(x2 * w), int(y2 * h)


def detect_belt_roi(frame):
    """Button on the live page: find the (empty) dark belt between the wooden walls."""
    small = cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA).astype(np.float32)
    spread = small.max(axis=2) - small.min(axis=2)
    grey = small[(spread < 45) & (small.mean(axis=2) < 150)]
    if len(grey) < 3000:
        return None
    med = np.maximum(np.median(grey, axis=0), 1.0)
    small = np.clip(small * (med.mean() / med), 0, 255).astype(np.uint8)
    lab = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    a, b = lab[..., 1] - 128, lab[..., 2] - 128
    m = ((lab[..., 0] < 175) & (np.hypot(a, b) < 13) & (b < 8)).astype(np.uint8)
    pad = cv2.copyMakeBorder(m, 30, 30, 30, 30, cv2.BORDER_REPLICATE)
    pad = cv2.morphologyEx(pad, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    m = cv2.morphologyEx(pad, cv2.MORPH_OPEN, np.ones((31, 31), np.uint8))[30:-30, 30:-30]
    n, labels, stats, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    belt = labels == 1 + int(stats[1:, cv2.CC_STAT_AREA].argmax())
    if belt.mean() < 0.20:
        return None

    def longest(ok):
        best, start = (0, 0), None
        for k, v in enumerate(list(ok) + [False]):
            if v and start is None:
                start = k
            elif not v and start is not None:
                best, start = max(best, (start, k), key=lambda r: r[1] - r[0]), None
        return best
    width = belt.sum(1)
    y1, y2 = longest(width > 0.85 * np.percentile(width, 90))
    if y2 - y1 < 108:
        return None
    x1, x2 = longest(belt[y1:y2].mean(0) > 0.85)
    if x2 - x1 < 60:
        return None
    x1, x2 = x1 + 3 * (x1 > 0), x2 - 3 * (x2 < 320)
    y1, y2 = y1 + 3 * (y1 > 0), y2 - 3 * (y2 < 180)
    return x1 / 320, y1 / 180, x2 / 320, y2 / 180


WB_AUTO, WB_GAINS = True, None              # (names used by web_view.py)
_wb = None


def auto_white_balance(frame):
    """(b, g, r) gains that make the grey belt neutral; measured on belt pixels only, so a
    ball that fills the picture cannot wash out its own colour."""
    global _wb
    small = frame[::8, ::8].reshape(-1, 3).astype(np.float32)
    chroma, bright = small.max(axis=1) - small.min(axis=1), small.mean(axis=1)
    grey = small[(chroma < 35) & (bright > 25) & (bright < 200)]
    if len(grey) < 0.10 * len(small):
        if _wb is not None:
            return _wb
        grey = small
    med = np.maximum(np.median(grey, axis=0), 1.0)
    gains = med.mean() / med
    _wb = gains if _wb is None else 0.8 * _wb + 0.2 * gains
    return _wb


def crop_roi(frame):
    """The belt area, white balanced."""
    x1, y1, x2, y2 = roi_box(frame)
    gains = auto_white_balance(frame)
    table = np.clip(np.arange(256, dtype=np.float32)[:, None] * gains, 0, 255).astype(np.uint8)
    return cv2.LUT(frame[y1:y2, x1:x2], table.reshape(1, 256, 3))


# ------------------------- models (YOLO, OpenCV DNN) -----------------
_net, _names, _size = None, [], 224         # our trained YOLOv8n-cls
_yolo = None                                # standard YOLOv8n, only without our model


def load_models():
    """Load and run once, so the first real ball is not slowed down."""
    global _net, _names, _size, _yolo
    try:
        with open(os.path.splitext(BALL_MODEL)[0] + ".json") as f:
            info = json.load(f)
        net = cv2.dnn.readNetFromONNX(BALL_MODEL)
        _names, _size = info["names"], int(info["imgsz"])
        _net = net
        blank = np.zeros((_size, _size, 3), np.uint8)
        predict(blank, None)
        t = now()
        predict(blank, None)
        log.info("trained YOLO model ready: %s, %.0f ms per picture", _names, 1000 * (now() - t))
    except (cv2.error, OSError, ValueError, KeyError) as e:
        _net = None
        log.error("TRAINED MODEL NOT LOADED (%s) - using standard YOLO + colour instead", e)
        try:
            _yolo = cv2.dnn.readNetFromONNX(YOLO_MODEL)
        except (cv2.error, OSError) as e2:
            log.error("standard YOLO not loaded either (%s) - colour only", e2)


def predict(roi, ball):
    """Probabilities of all classes for a belt picture (BGR)."""
    h, w = roi.shape[:2]
    side = min(h, w)
    if max(h, w) > 1.1 * side and ball is not None:        # wide area: the square around the ball
        bx, by, bw, bh = cv2.boundingRect(ball.contour)
        x0 = int(np.clip(bx + bw // 2 - side // 2, 0, w - side))
        y0 = int(np.clip(by + bh // 2 - side // 2, 0, h - side))
        roi = roi[y0:y0 + side, x0:x0 + side]
        h, w = side, side
    k = _size / side                                       # = Ultralytics' own preprocessing
    img = cv2.resize(roi, (max(_size, round(w * k)), max(_size, round(h * k))))
    y, x = (img.shape[0] - _size) // 2, (img.shape[1] - _size) // 2
    img = img[y:y + _size, x:x + _size]
    _net.setInput(cv2.dnn.blobFromImage(img, 1 / 255.0, swapRB=True))
    p = _net.forward().reshape(-1).astype(np.float64)
    if p.min() < 0 or abs(p.sum() - 1) > 0.01:             # logits -> probabilities
        p = np.exp(p - p.max())
        p /= p.sum()
    return p


def yolo_sees_ball(roi):
    """Standard YOLOv8n: is there a ball-like thing? True if YOLO is not available."""
    if _yolo is None:
        return True
    side = max(roi.shape[:2])
    square = np.zeros((side, side, 3), np.uint8)
    square[:roi.shape[0], :roi.shape[1]] = roi
    _yolo.setInput(cv2.dnn.blobFromImage(square, 1 / 255.0, (YOLO_INPUT, YOLO_INPUT), swapRB=True))
    scores = _yolo.forward()[0].T[:, 4:]
    return bool(scores[:, list(YOLO_CLASSES)].max() >= YOLO_CONF)


# ------------------------------ decision -----------------------------
def is_round(ball):
    return ball.circ >= ROUND_MIN_CIRCULARITY and ball.axis >= ROUND_MIN_AXIS_RATIO


def decide(cls, conf, ball, whole):
    """Pipeline steps 7 + 11: (name, door, reason). whole = the complete ball was seen."""
    seen = f"{ball.colour} {ball.share:.0%}, round {ball.circ:.2f}/{ball.axis:.2f}" if ball else "no outline"
    why = f"model {cls} {conf:.0%}; measured {seen}"
    if cls == "empty":
        return "undefined", -1, why
    clear_round = ball is not None and whole and ball.whole and is_round(ball) and ball.circ >= COLOUR_RESCUE_CIRC
    if conf < MODEL_MIN_CONF:
        if clear_round and ball.colour in BALL_DOORS and ball.share >= COLOUR_RESCUE_SHARE:
            return ball.colour, BALL_DOORS[ball.colour], why + " -> measured colour used"
        return "undefined", -1, why + " -> model unsure"
    if (cls == "blue" and cls not in BALL_DOORS and conf < COLOUR_VETO_BELOW_CONF and clear_round
            and ball.colour == "turquoise" and ball.share >= 0.90):
        return "turquoise", BALL_DOORS["turquoise"], why + " -> measured colour used"
    if cls not in BALL_DOORS:
        return f"reject_{cls}", -1, why
    if (conf < COLOUR_VETO_BELOW_CONF and ball is not None and ball.colour not in (cls, "none")
            and {cls, ball.colour} != {"pink", "orange"} and ball.share >= COLOUR_VETO_SHARE):
        return "undefined", -1, why + " -> they disagree"
    if ball is None and conf < 0.90:
        return "undefined", -1, why + " -> no ball outline"
    if whole and ball is not None and ball.whole and not is_round(ball):
        return "reject_not_round", -1, why
    return cls, BALL_DOORS[cls], why


def draw(roi, ball, name, door, reason):
    """Photo for ~/ball_sorter_images."""
    img = roi.copy()
    colour = (0, 255, 0) if door >= 0 else (0, 0, 255)
    if ball is not None:
        cv2.drawContours(img, [ball.contour], -1, colour, 3)
    cv2.putText(img, f"{name} (door {door})", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.1, colour, 2)
    cv2.putText(img, reason, (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 1)
    return img


def classify(frame):
    """One photo -> (name, door, reason, picture)."""
    roi = crop_roi(frame)
    ball = ball_mask.find(roi)[0]
    if _net is not None:
        p = predict(roi, ball)
        i = int(p.argmax())
        name, door, reason = decide(_names[i], float(p[i]), ball, ball is not None and ball.whole)
    else:
        name, door, reason = decide_without_model(roi, ball)
    return name, door, reason, draw(roi, ball, name, door, reason)


def decide_without_model(roi, ball):
    """Emergency only: model file missing."""
    if ball is None or not ball.whole:
        return "undefined", -1, "no whole ball"
    why = f"measured {ball.colour} {ball.share:.0%}, round {ball.circ:.2f}/{ball.axis:.2f} (no trained model)"
    if ball.colour in BALL_DOORS and ball.share >= MODEL_MIN_CONF and is_round(ball) and yolo_sees_ball(roi):
        return ball.colour, BALL_DOORS[ball.colour], why
    return "undefined", -1, why


_last_ball_seen = -1e9


def watch_ball(cam, t_ir, next_ir=lambda: None):
    """Pipeline step 6: from the IR moment on look at every new picture, average the model
    over the pictures that show the ball, decide. The belt keeps moving.
    next_ir() = IR time of the ball after this one, if there is one already.
    Returns (name, door, reason, picture); name None = nothing came (false IR signal)."""
    global _last_ball_seen
    # the previous ball may still be under the camera: wait until it has left
    need_clear = t_ir - _last_ball_seen < PREV_BALL_CLEAR_S
    whole, part = [], []                                   # (probs, ball, roi)
    t, got, first_seen = t_ir, 0, None

    def mean(use):
        p = np.mean([u[0] for u in use], axis=0)
        i = int(p.argmax())
        return _names[i], float(p[i]), max(use, key=lambda u: u[0][i])

    while now() - t_ir < WATCH_MAX_S:
        if now() - t_ir >= PINK_ANSWER_S:                  # servo 1 needs its answer now
            if whole:
                break
            if part:                                       # no complete outline, but the model knows
                cls, conf, _ = mean(part)
                if conf >= (MODEL_MIN_CONF if BALL_DOORS.get(cls) == 0 else 0.90) \
                        and (BALL_DOORS.get(cls) == 0 or len(part) >= WATCH_FRAMES):
                    break
        frame = cam.frame_after(t, timeout=0.1)
        if frame is None:
            continue
        got += 1
        t = now()
        roi = crop_roi(frame)
        ball = ball_mask.find(roi)[0]
        if _net is None:
            if ball is not None and ball.whole:
                name, door, reason = decide_without_model(roi, ball)
                return name, door, reason, draw(roi, ball, name, door, reason)
            continue
        p = predict(roi, ball)
        empty = _names[int(p.argmax())] == "empty"
        if not empty:
            _last_ball_seen = t
        if need_clear:
            need_clear = not empty
            continue
        if empty:
            if whole:                                      # the ball was here and has left
                break
            continue
        if ball is None and p.max() < 0.90:
            continue                                       # only a guess about an empty belt
        if first_seen is None:
            first_seen = t
        if next_ir() is not None and first_seen > next_ir():
            _last_ball_seen = -1e9                         # it appeared after the NEXT IR signal:
            return None, -1, "the ball belongs to the next IR signal", None   # this one was false
        if ball is not None and ball.whole:
            whole.append((p, ball, roi))
            if len(whole) >= WATCH_FRAMES:
                break
        else:                                              # still entering / leaving (or no outline)
            part = (part + [(p, ball, roi)])[-WATCH_FRAMES:]

    use = whole or part
    took = f"{now() - t_ir:.2f}s after the IR"
    if not use:
        if not got:
            return "undefined", -1, "NO PICTURES from the camera - check its cable", None
        if need_clear:
            return "undefined", -1, "balls too close together", None
        return None, -1, f"nothing under the camera, {got} pictures, {took}", None
    cls, conf, (_, ball, roi) = mean(use)
    name, door, reason = decide(cls, conf, ball, bool(whole))
    reason = f"{reason} [{len(use)} pictures, {'whole ball' if whole else 'ball at the edge'}, {took}]"
    return name, door, reason, draw(roi, ball, name, door, reason)


# ------------------------------ Arduino ------------------------------
class Arduino:
    def __init__(self, port):
        import serial                                      # here: --test-image works without it
        self.ser = serial.Serial(port, SERIAL_BAUD, timeout=0.1, write_timeout=2)
        self.lock = threading.Lock()
        self.new_sketch = False                            # VERSION line seen
        log.info("Arduino on %s", port)

    def send(self, text, quiet=False):
        with self.lock:
            self.ser.write((text + "\n").encode())
        if not quiet:
            log.info("-> %s", text)

    def readline(self):
        return self.ser.readline().decode(errors="ignore").strip()


def open_arduino():
    waiting = False
    while True:
        for port in [SERIAL_PORT] if SERIAL_PORT else sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")):
            try:
                return Arduino(port)
            except OSError as e:                           # serial.SerialException is an OSError
                log.warning("cannot open %s: %s", port, e)
        if not waiting:
            log.warning("NO ARDUINO - check its USB cable (trying again every second)")
        waiting = True
        time.sleep(1)


def save_photo(num, name, picture):
    try:
        os.makedirs(IMAGE_DIR, exist_ok=True)
        cv2.imwrite(os.path.join(IMAGE_DIR, f"{time.strftime('%m%d_%H%M%S')}_ball{num:04d}_{name}.jpg"), picture)
        files = sorted(glob.glob(os.path.join(IMAGE_DIR, "*.jpg")), key=os.path.getmtime)
        for old in files[:-IMAGE_KEEP]:
            os.remove(old)
    except OSError as e:
        log.warning("photo not saved: %s", e)


def handle_ball(cam, arduino, counter, num, t_ir, next_ir):
    """Pipeline steps 6-8 for one ball."""
    late = now() - t_ir
    if late > WATCH_MAX_S:
        name, door, reason, picture = "undefined", -1, f"Pi was busy for {late:.1f}s", None
    else:
        name, door, reason, picture = watch_ball(cam, t_ir, next_ir)
    if name is None:
        log.info("ball %d: %s -> false IR signal, not counted", num, reason)
        if arduino.new_sketch:
            arduino.send(f"N,{num}")
            return
        name = "undefined"                                 # old sketch does not know "N"
    arduino.send(f"C,{num},{door},{name}")
    counter.add(num, name, door, reason)
    log.info("ball %d -> %s (door %d) [%s]", num, name, door, reason)
    if SAVE_IMAGES and picture is not None:
        save_photo(num, name, picture)


def worker(jobs, cam, counter):
    def next_ir():
        try:
            return jobs.queue[0][2]
        except IndexError:
            return None

    while True:
        arduino, num, t_ir = jobs.get()
        try:
            handle_ball(cam, arduino, counter, num, t_ir, next_ir)
        except Exception as e:                             # one bad ball must not stop the rest
            log.error("ball %d: %s: %s", num, type(e).__name__, e)


def clear(jobs):
    try:
        while True:
            jobs.get_nowait()
    except queue.Empty:
        pass


def serve(arduino, jobs, counter, vision_ready):
    """Talk to the Arduino until its cable is pulled (raises OSError then)."""
    ready, started, confirmed = False, 0.0, False
    opened = now()
    next_ping = 0.0
    while True:
        # step 3: START as soon as the Arduino (and camera + model) are ready
        if not started and (ready or now() - opened > 12) and vision_ready():
            if not arduino.new_sketch:
                log.warning("the Arduino has an OLD sketch - upload restart_configure/arduino/ball_sorter")
            arduino.send("START")
            started, confirmed = now(), False
        elif started and not confirmed and now() - started > 3:
            started = 0.0                                  # no RUNNING came back: say it again
        if now() >= next_ping:                             # "the Pi is alive"
            arduino.send("PING", quiet=True)
            next_ping = now() + 1.0

        line = arduino.readline()
        if not line or line == "PONG":
            continue
        kind, _, rest = line.partition(",")
        number = int(rest.split(",")[0]) if rest.split(",")[0].isdigit() else None
        if kind == "T" and number is not None:             # step 5
            jobs.put((arduino, number, now()))
            log.info("<- %s", line)
            continue
        log.log(logging.WARNING if kind in ("TOOLATE", "TIMEOUT", "LATE", "STOPPED") else logging.INFO, "<- %s", line)
        if kind == "VERSION":
            arduino.new_sketch = True
        elif kind == "READY":                              # power-up, or it restarted by itself
            if started:
                log.warning("the Arduino RESTARTED - its power dipped (motor / servos on a weak supply?)")
            clear(jobs)
            ready, started = True, 0.0
        elif kind == "RUNNING":
            confirmed = True
        elif line == "STOPPED,no Pi":
            clear(jobs)
            ready, started = True, 0.0
        elif kind == "TOOLATE" and number is not None:
            counter.to_undefined(number)


def run():
    cam = Camera()
    models = threading.Thread(target=load_models, daemon=True)
    models.start()
    begin = now()
    warned = []

    def vision_ready():
        if cam.ready() and not models.is_alive():
            return True
        if now() - begin < VISION_WAIT_S:
            return False
        if not warned:
            warned.append(1)
            log.warning("starting the belt WITHOUT a working camera: every ball will be undefined")
        return True

    log.info("belt %.1f cm/s, IR -> camera %.0f cm, IR -> servos %s cm, pink answered within %.1fs",
             BELT_SPEED_CM_S, DIST_IR_TO_CAMERA_CM, DIST_IR_TO_SERVO_CM, PINK_ANSWER_S)
    import web_view
    counter, page = web_view.Counter(), None
    if WEB_PORT:
        try:
            page = web_view.WebView(sys.modules[__name__], cam, counter, WEB_PORT)
        except OSError as e:
            log.warning("no live page on port %d: %s", WEB_PORT, e)
    jobs = queue.Queue()
    threading.Thread(target=worker, args=(jobs, cam, counter), daemon=True).start()

    while True:
        arduino = open_arduino()
        if page:
            page.on_reset = lambda a=arduino: a.send("RESET")  # LCD counters too
        try:
            serve(arduino, jobs, counter, vision_ready)
        except OSError as e:
            log.error("Arduino cable: %s -> connecting again", e)
            time.sleep(1)
        finally:
            clear(jobs)
            try:
                arduino.send("STOP")
                arduino.ser.close()
            except OSError:
                pass


def test_servos():
    arduino = open_arduino()
    end = now() + 12
    while now() < end and arduino.readline() != "READY":
        pass
    for s in (1, 2, 3):
        print(f"servo {s} should open for 1 second NOW")
        arduino.send(f"TEST,{s}")
        end = now() + 2.5
        while now() < end:
            line = arduino.readline()
            if line:
                print("  Arduino:", line)


def quiet_c_libraries():
    """The camera's JPEG warnings would fill the log (and wear out the SD card)."""
    try:
        sys.stderr.flush()
        sys.stderr = os.fdopen(os.dup(2), "w", buffering=1)
        os.dup2(os.open(os.devnull, os.O_WRONLY), 2)
    except (OSError, ValueError):
        pass


def main():
    parser = argparse.ArgumentParser(description="BRAINWAVE ball sorter - Raspberry Pi side")
    parser.add_argument("--test-image", help="only classify this photo and exit")
    parser.add_argument("--test-servos", action="store_true", help="swing servo 1, 2, 3 and exit")
    args = parser.parse_args()
    if not args.test_image:
        quiet_c_libraries()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    load_roi()
    if args.test_servos:
        test_servos()
    elif args.test_image:
        img = cv2.imread(args.test_image)
        if img is None:
            sys.exit(f"cannot read {args.test_image}")
        load_models()
        name, door, reason, picture = classify(img)
        print(f"{name} (door {door}) - {reason}")
        cv2.imwrite("test_result.jpg", picture)
    else:
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # service stop -> "STOP" is sent
        run()


if __name__ == "__main__":
    main()
