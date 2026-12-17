iremnur@yigido:~ $ cat bkp/old_takip.py
import math
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
from gpiozero import AngularServo
from libcamera import controls
from picamera2 import Picamera2

CAMERA_PROFILES = {
    'fast': {'sensor_size': (1536, 864), 'fps': 90.0, 'exposure_us': 8000,
             'hfov': 79.0, 'vfov': 49.0},
    'balanced': {'sensor_size': (1536, 864), 'fps': 60.0, 'exposure_us': 10000,
                 'hfov': 79.0, 'vfov': 49.0},
    'wide': {'sensor_size': (2304, 1296), 'fps': 56.0, 'exposure_us': 10000,
             'hfov': 102.0, 'vfov': 67.0},
}
CAM_PROFILE = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] in CAMERA_PROFILES else 'balanced'
_PROFILE = CAMERA_PROFILES[CAM_PROFILE]

SENSOR_SIZE = _PROFILE['sensor_size']
TARGET_FPS = _PROFILE['fps']
LOCK_EXPOSURE_US = _PROFILE['exposure_us']
CAM_HFOV_DEG = _PROFILE['hfov']
CAM_VFOV_DEG = _PROFILE['vfov']
WIDTH, HEIGHT = 640, 360
CENTER = (WIDTH // 2, HEIGHT // 2)


def px_per_deg(axis):
    """Camera pixels per camera degree along an image axis (0 = x, 1 = y), from the profile's field of view."""
    return WIDTH / CAM_HFOV_DEG if axis == 0 else HEIGHT / CAM_VFOV_DEG

MIN_AREA = 300
MIN_CIRCULARITY = 0.35
MIN_EXTENT = 0.25
MIN_ASPECT, MAX_ASPECT = 0.45, 2.20
GHOST_DURATION = 0.75
MAX_UNCERTAINTY = 180
MEASUREMENT_STD = 8.0
JERK_STD = 650.0
GATE = 13.82
MIN_CONFIRM_HITS = 2
TENTATIVE_GRACE = 0.15
MIN_GHOST_HITS = 2
SERVO_GHOST_HOLD = 0.2
SEND_INTERVAL = 0.10

MANUAL_FOCUS_DIOPTERS = None
DEBUG_REJECTS = True

PAN_PIN = 18
TILT_PIN = 13
PAN_MIN, PAN_MAX, PAN_CENTER = 10.0, 170.0, 90.0
TILT_MIN, TILT_MAX, TILT_CENTER = 25.0, 155.0, 90.0

# --- gimbal geometry, measured with test_all.py (python3 test/test_all.py all) ---
# The camera is rotated 90 deg on the gimbal: the pan servo moves the image along y and the tilt servo
# along x. If you remount the camera upright, set AXES_SWAPPED = False and re-measure PAN_DIR / TILT_DIR.
AXES_SWAPPED = True
PAN_AXIS = 1 if AXES_SWAPPED else 0      # image axis (0 = x, 1 = y) whose error drives the pan servo
TILT_AXIS = 0 if AXES_SWAPPED else 1     # image axis whose error drives the tilt servo
PAN_DIR = 1                               # angle += DIR * rate * dt, rate from the error on that axis
TILT_DIR = -1

GIMBAL_CLOSED_LOOP = True
TILT_CAMERA_MOVES = True

SERVO_INTERVAL = 0.02
ERR_ALPHA = 1.0
DEADBAND_ENTER_DEG = 0.8
DEADBAND_EXIT_DEG = 1.6
DEADBAND_ENTER_PAN_PX = DEADBAND_ENTER_DEG * px_per_deg(PAN_AXIS)
DEADBAND_EXIT_PAN_PX = DEADBAND_EXIT_DEG * px_per_deg(PAN_AXIS)
DEADBAND_ENTER_TILT_PX = DEADBAND_ENTER_DEG * px_per_deg(TILT_AXIS)
DEADBAND_EXIT_TILT_PX = DEADBAND_EXIT_DEG * px_per_deg(TILT_AXIS)

# Image pixels the balloon moves per +1 deg of servo command, measured with test_all.py in the 'balanced'
# profile (1536x864 mode, 79 x 49 deg). Rescaled by the field of view when another profile is used.
# Measure again if you change the servo pulse range (SysfsServo duty) or the gimbal mechanics.
MEASURED_HFOV_DEG, MEASURED_VFOV_DEG = 79.0, 49.0
PAN_PX_PER_DEG_MEASURED = 3.26
TILT_PX_PER_DEG_MEASURED = 2.69
PAN_PX_PER_DEG = PAN_PX_PER_DEG_MEASURED * (
    MEASURED_HFOV_DEG / CAM_HFOV_DEG if PAN_AXIS == 0 else MEASURED_VFOV_DEG / CAM_VFOV_DEG)
TILT_PX_PER_DEG = TILT_PX_PER_DEG_MEASURED * (
    MEASURED_HFOV_DEG / CAM_HFOV_DEG if TILT_AXIS == 0 else MEASURED_VFOV_DEG / CAM_VFOV_DEG)

# Loop speed in 1/s (time constant 1/LOOP_GAIN). This was 3.0 in the hardware test; lower it if it hunts.
# KP is deg per px per second, so the loop speed does not depend on servo range or lens.
LOOP_GAIN = 3.0
KD_LEAD_S = 0.067                 # velocity feed-forward lead time (same ratio as the old KD / KP)
PAN_KP = LOOP_GAIN / PAN_PX_PER_DEG
PAN_KI = 0.0
PAN_KD = PAN_KP * KD_LEAD_S
TILT_KP = LOOP_GAIN / TILT_PX_PER_DEG
TILT_KI = 0.0
TILT_KD = TILT_KP * KD_LEAD_S
MAX_I_DPS = 25.0
MAX_SERVO_DPS = 180.0
SERVO_MIN_STEP = 0.10
RETURN_HOME_TIMEOUT = None

STREAM_ENABLED = True
STREAM_HOST = '0.0.0.0'
STREAM_PORT = 8080
STREAM_FPS = 15.0
STREAM_JPEG_QUALITY = 75
DRAW_UNCERTAINTY = False
DRAW_ROI = False

# Minimum saturation of "red". 90 let a hand merge into the balloon blob (center about 37 px off on a real
# frame); 140 does not. Skin and shaded hands are far less saturated than the balloon.
S_MIN = 140
LOWER_RED_1 = np.array([0, S_MIN, 50], dtype=np.uint8)
UPPER_RED_1 = np.array([10, 255, 255], dtype=np.uint8)
LOWER_RED_2 = np.array([160, S_MIN, 50], dtype=np.uint8)
UPPER_RED_2 = np.array([179, 255, 255], dtype=np.uint8)

BLUR_KERNEL = (3, 3)
KERNEL_OPEN = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
KERNEL_CLOSE = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
CHI2_95 = 5.991

REJECTS = {'nomask': 0, 'area': 0, 'aspect': 0, 'extent': 0, 'circ': 0, 'ok': 0}

INDEX_HTML = (
    b'<!doctype html><html><head><meta charset="utf-8">'
    b'<title>Balon Takip Stream</title>'
    b'<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;'
    b'display:flex;flex-direction:column;align-items:center;height:100vh}'
    b'.bar{padding:8px;display:flex;gap:10px}'
    b'button{padding:6px 14px;cursor:pointer;border:0;border-radius:4px;background:#333;color:#fff}'
    b'button.on{background:#0a7}'
    b'img{max-width:100%;max-height:calc(100vh - 48px);object-fit:contain}</style></head><body>'
    b'<div class="bar">'
    b'<button id="b1" class="on" onclick="setMode(\'stream\')">Camera</button>'
    b'<button id="b2" onclick="setMode(\'mask\')">Red Mask (HSV)</button>'
    b'</div><img id="v" src="/stream.mjpg"><script>'
    b'function setMode(m){'
    b'document.getElementById("v").src=(m==="mask"?"/mask.mjpg":"/stream.mjpg")+"?t="+Date.now();'
    b'document.getElementById("b1").className=m==="stream"?"on":"";'
    b'document.getElementById("b2").className=m==="mask"?"on":"";}'
    b'</script></body></html>'
)


def clamp(val, low, high):
    return low if val < low else (high if val > high else val)


def inv_2x2(S):
    a, b = float(S[0, 0]), float(S[0, 1])
    c = float(S[1, 1])
    det = a * c - b * b
    if det <= 1e-12:
        return np.linalg.pinv(S)
    inv_det = 1.0 / det
    return np.array([[c * inv_det, -b * inv_det],
                     [-b * inv_det, a * inv_det]])


class KalmanTracker:
    def __init__(self, measurement, size, now):
        self.x = np.zeros(6, dtype=float)
        self.x[:2] = measurement
        self.P = np.diag([8, 8, 300, 300, 700, 700]) ** 2.0
        self.H = np.eye(2, 6)
        self.R = np.eye(2) * (MEASUREMENT_STD ** 2)
        self.I = np.eye(6)
        self.last_seen = now
        self.size = size
        self.hits = 1

    @staticmethod
    def model(dt):
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt3 * dt
        dt5 = dt4 * dt
        F = np.eye(6)
        F[0, 2] = F[1, 3] = dt
        F[0, 4] = F[1, 5] = 0.5 * dt2
        F[2, 4] = F[3, 5] = dt
        block = np.array([
            [dt5 / 20.0, dt4 / 8.0, dt3 / 6.0],
            [dt4 / 8.0,  dt3 / 3.0, dt2 / 2.0],
            [dt3 / 6.0,  dt2 / 2.0, dt]
        ]) * (JERK_STD ** 2)
        Q = np.zeros((6, 6))
        for axis in ([0, 2, 4], [1, 3, 5]):
            Q[np.ix_(axis, axis)] = block
        return F, Q

    def predict(self, dt):
        F, Q = self.model(dt)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.P = (self.P + self.P.T) * 0.5

    def innovation_covariance(self):
        return self.P[:2, :2] + self.R

    def correct(self, measurement, size, now):
        residual = measurement - self.x[:2]
        S_inv = inv_2x2(self.innovation_covariance())
        HP = self.P[:2, :]
        K = HP.T @ S_inv
        self.x += K @ residual
        A = self.I - K @ self.H
        self.P = A @ self.P @ A.T + K @ self.R @ K.T
        self.P = (self.P + self.P.T) * 0.5
        self.last_seen = now
        self.size = size
        self.hits += 1


def uncertainty(covariance):
    a = float(covariance[0, 0])
    b = float(covariance[0, 1])
    c = float(covariance[1, 1])
    trace = a + c
    diff = a - c
    disc = math.hypot(diff, 2.0 * b)
    lam1 = max(0.0, 0.5 * (trace + disc))
    lam2 = max(0.0, 0.5 * (trace - disc))
    major = math.sqrt(CHI2_95 * lam1)
    minor = math.sqrt(CHI2_95 * lam2)
    angle = 0.5 * math.degrees(math.atan2(2.0 * b, diff)) if (diff != 0.0 or b != 0.0) else 0.0
    return major, minor, angle


def compute_roi(tracker):
    if tracker is None:
        return None
    S = tracker.innovation_covariance()
    half_w = math.ceil(math.sqrt(GATE * max(float(S[0, 0]), 1.0))) + max(tracker.size[0], 40) + 40
    half_h = math.ceil(math.sqrt(GATE * max(float(S[1, 1]), 1.0))) + max(tracker.size[1], 40) + 40
    cx = int(round(float(tracker.x[0])))
    cy = int(round(float(tracker.x[1])))
    x1 = max(0, cx - half_w)
    y1 = max(0, cy - half_h)
    x2 = min(WIDTH, cx + half_w)
    y2 = min(HEIGHT, cy + half_h)
    if x2 - x1 < 40 or y2 - y1 < 40:
        return None
    if (x2 - x1) * (y2 - y1) >= 0.6 * WIDTH * HEIGHT:
        return None
    return x1, y1, x2, y2


def compute_red_mask(src):
    hsv = cv2.cvtColor(cv2.blur(src, BLUR_KERNEL), cv2.COLOR_BGR2HSV)
    mask1 = cv2.inRange(hsv, LOWER_RED_1, UPPER_RED_1)
    mask2 = cv2.inRange(hsv, LOWER_RED_2, UPPER_RED_2)
    mask = cv2.bitwise_or(mask1, mask2)
    if cv2.countNonZero(mask) < MIN_AREA // 2:
        return None
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL_OPEN)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL_CLOSE)
    return mask


def body_center(hull):
    """Center of the round part of a blob (ignores the knot and string).

    Uses the hull pixels that are far from its edge (distance transform) and returns their centroid.
    """
    rx, ry, rw, rh = cv2.boundingRect(hull)
    roi = np.zeros((rh, rw), dtype=np.uint8)
    cv2.fillPoly(roi, [hull - np.array([rx, ry], dtype=hull.dtype)], 255)
    dist = cv2.distanceTransform(roi, cv2.DIST_L2, 3)
    dmax = float(dist.max())
    if dmax <= 0:
        return None, 0.0
    core = (dist >= 0.7 * dmax).astype(np.uint8)
    m = cv2.moments(core, binaryImage=True)
    if m['m00'] == 0:
        return None, dmax
    return (rx + m['m10'] / m['m00'], ry + m['m01'] / m['m00']), dmax


def detect(frame, roi=None):
    if roi is not None:
        x1, y1, x2, y2 = roi
        src = frame[y1:y2, x1:x2]
    else:
        x1 = y1 = 0
        src = frame

    mask = compute_red_mask(src)
    if mask is None or cv2.countNonZero(mask) < MIN_AREA:
        REJECTS['nomask'] += 1
        return []

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        hull = cv2.convexHull(contour)
        area = cv2.contourArea(hull)
        if area < MIN_AREA:
            REJECTS['area'] += 1
            continue
        rx, ry, rw, rh = cv2.boundingRect(hull)
        if rw <= 0 or rh <= 0:
            continue
        aspect = rw / rh
        if aspect < MIN_ASPECT or aspect > MAX_ASPECT:
            REJECTS['aspect'] += 1
            continue
        if area / (rw * rh) < MIN_EXTENT:
            REJECTS['extent'] += 1
            continue
        perimeter = cv2.arcLength(hull, True)
        if perimeter <= 0 or 4.0 * math.pi * area / (perimeter * perimeter) < MIN_CIRCULARITY:
            REJECTS['circ'] += 1
            continue
        M = cv2.moments(hull)
        if M['m00'] == 0:
            continue
        core, _ = body_center(hull)
        if core is not None:
            point = np.array([core[0] + x1, core[1] + y1])
        else:
            point = np.array([M['m10'] / M['m00'] + x1, M['m01'] / M['m00'] + y1])
        candidates.append((point, (rx + x1, ry + y1, rw, rh), area))
        REJECTS['ok'] += 1
    return candidates


def select_target(candidates, tracker):
    if not candidates:
        return None
    if tracker is None:
        return max(candidates, key=lambda c: c[2])
    residuals = np.array([c[0] - tracker.x[:2] for c in candidates])
    S_inv = inv_2x2(tracker.innovation_covariance())
    distances = np.sum((residuals @ S_inv) * residuals, axis=1)
    index = int(np.argmin(distances))
    return candidates[index] if distances[index] <= GATE else None


def associate_and_update(tracker, candidates, now):
    candidate = select_target(candidates, tracker)
    if candidate is not None:
        point, rect, _ = candidate
        if tracker is None:
            tracker = KalmanTracker(point, rect[2:], now)
        else:
            tracker.correct(point, rect[2:], now)
        status = 'TRACKING' if tracker.hits >= MIN_CONFIRM_HITS else 'TENTATIVE'
        return tracker, candidate, status

    if tracker is not None:
        major, _, _ = uncertainty(tracker.P)
        age = now - tracker.last_seen
        if tracker.hits >= MIN_GHOST_HITS and major <= MAX_UNCERTAINTY:
            return tracker, None, 'GHOST'
        if tracker.hits < MIN_CONFIRM_HITS and age <= TENTATIVE_GRACE and major <= MAX_UNCERTAINTY:
            return tracker, None, 'TENTATIVE'
    return None, None, 'LOST'


def pixel(point):
    return tuple(int(round(float(v))) for v in point[:2])


def inside(point):
    return 0 <= point[0] < WIDTH and 0 <= point[1] < HEIGHT


def draw_debug(frame, overlay):
    status, fps, roi, pos, speed, rect, det_pt, size, uncert, pan, tilt = overlay
    if DRAW_ROI and roi is not None:
        cv2.rectangle(frame, (roi[0], roi[1]), (roi[2], roi[3]), (120, 120, 120), 1)

    locked = False
    if status != 'LOST' and pos is not None:
        err_x = pos[0] - CENTER[0]
        err_y = pos[1] - CENTER[1]
        locked = (status == 'TRACKING' and abs(err_x) <= 5 and abs(err_y) <= 5)

        if status == 'TRACKING':
            color = (0, 255, 0)
        elif status == 'TENTATIVE':
            color = (255, 255, 0)
        else:
            color = (0, 165, 255)

        if rect is not None:
            rx, ry, rw, rh = rect
            cv2.rectangle(frame, (rx, ry), (rx + rw, ry + rh), color, 2)
            if det_pt is not None:
                cv2.circle(frame, det_pt, 4, (255, 0, 0), -1)
        else:
            cv2.drawMarker(frame, pos, color, cv2.MARKER_TILTED_CROSS, 18, 2)

        major, minor, angle = uncert
        if DRAW_UNCERTAINTY:
            cv2.ellipse(frame, pos, (max(1, round(major)), max(1, round(minor))),
                        angle, 0, 360, color, 1)
        cv2.circle(frame, pos, 5, (255, 0, 255), -1)
        cv2.line(frame, CENTER, pos, (0, 255, 255), 1)
        lines = [
            f'{status}{" [LOCKED]" if locked else ""} | FPS: {fps:.1f}',
            f'Pos: {pos[0]}, {pos[1]} | Err: {err_x:+d}, {err_y:+d}',
            f'Pan: {pan:.1f} deg | Tilt: {tilt:.1f} deg',
            f'Speed: {speed:.1f} px/s | Unc: {major:.1f} px',
        ]
    else:
        color = (0, 0, 255)
        lines = [
            f'LOST | FPS: {fps:.1f}',
            f'Pan: {pan:.1f} deg | Tilt: {tilt:.1f} deg',
        ]

    for i, line in enumerate(lines):
        p = (10, 22 + i * 20)
        cv2.putText(frame, line, p, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_8)
        cv2.putText(frame, line, p, cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_8)

    cross_color = (0, 255, 0) if locked else (0, 0, 255)
    cv2.drawMarker(frame, CENTER, cross_color, cv2.MARKER_CROSS, 24, 2)


class StreamHub:
    def __init__(self, quality=75):
        self.quality = quality
        self.stream_clients = 0
        self.mask_clients = 0
        self.stopped = False
        self._client_lock = threading.Lock()
        self._frame_cond = threading.Condition()
        self._stream_cond = threading.Condition()
        self._mask_cond = threading.Condition()
        self._pending = None
        self._stream_jpeg = None
        self._stream_seq = 0
        self._mask_jpeg = None
        self._mask_seq = 0
        self._worker = threading.Thread(target=self._encode_loop, daemon=True)
        self._worker.start()

    @property
    def has_clients(self):
        return (self.stream_clients + self.mask_clients) > 0

    def add_client(self, kind):
        with self._client_lock:
            if kind == 'mask':
                self.mask_clients += 1
            else:
                self.stream_clients += 1

    def remove_client(self, kind):
        with self._client_lock:
            if kind == 'mask':
                self.mask_clients = max(0, self.mask_clients - 1)
            else:
                self.stream_clients = max(0, self.stream_clients - 1)

    def submit(self, frame, overlay):
        with self._frame_cond:
            self._pending = (frame, overlay)
            self._frame_cond.notify()

    def wait_jpeg(self, kind, last_seq, timeout=1.0):
        cond = self._mask_cond if kind == 'mask' else self._stream_cond
        with cond:
            cur_seq = self._mask_seq if kind == 'mask' else self._stream_seq
            if cur_seq == last_seq and not self.stopped:
                cond.wait(timeout=timeout)
            if self.stopped:
                return None, last_seq
            if kind == 'mask':
                return self._mask_jpeg, self._mask_seq
            return self._stream_jpeg, self._stream_seq

    def stop(self):
        self.stopped = True
        with self._frame_cond:
            self._frame_cond.notify_all()
        with self._stream_cond:
            self._stream_cond.notify_all()
        with self._mask_cond:
            self._mask_cond.notify_all()

    def _encode_loop(self):
        params = [int(cv2.IMWRITE_JPEG_QUALITY), self.quality]
        blank_mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
        while True:
            with self._frame_cond:
                while self._pending is None and not self.stopped:
                    self._frame_cond.wait()
                if self.stopped:
                    return
                frame, overlay = self._pending
                self._pending = None

            if self.mask_clients > 0:
                mask = compute_red_mask(frame)
                mask_img = blank_mask if mask is None else mask
                ok, buf = cv2.imencode('.jpg', mask_img, params)
                if ok:
                    jpeg = buf.tobytes()
                    with self._mask_cond:
                        self._mask_jpeg = jpeg
                        self._mask_seq += 1
                        self._mask_cond.notify_all()

            if self.stream_clients > 0:
                draw_debug(frame, overlay)
                ok, buf = cv2.imencode('.jpg', frame, params)
                if ok:
                    jpeg = buf.tobytes()
                    with self._stream_cond:
                        self._stream_jpeg = jpeg
                        self._stream_seq += 1
                        self._stream_cond.notify_all()


class StreamHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        if path in ('/', '/index.html'):
            try:
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(INDEX_HTML)))
                self.end_headers()
                self.wfile.write(INDEX_HTML)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            return

        if path == '/stream.mjpg':
            kind = 'stream'
        elif path == '/mask.mjpg':
            kind = 'mask'
        else:
            try:
                self.send_error(404)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            return

        hub = self.server.hub
        self.connection.settimeout(5.0)
        hub.add_client(kind)
        last_seq = -1
        try:
            self.send_response(200)
            self.send_header('Age', '0')
            self.send_header('Cache-Control', 'no-cache, private')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
            self.end_headers()

            while not hub.stopped:
                jpeg, seq = hub.wait_jpeg(kind, last_seq, timeout=1.0)
                if jpeg is None or seq == last_seq:
                    continue
                last_seq = seq
                part = (
                    b'--FRAME\r\n'
                    b'Content-Type: image/jpeg\r\n'
                    + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode('ascii')
                    + jpeg
                    + b'\r\n'
                )
                self.wfile.write(part)
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            pass
        finally:
            hub.remove_client(kind)


class ThreadedHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def start_stream_server():
    hub = StreamHub(quality=STREAM_JPEG_QUALITY)
    server = ThreadedHTTPServer((STREAM_HOST, STREAM_PORT), StreamHandler)
    server.hub = hub
    threading.Thread(
        target=server.serve_forever,
        kwargs={'poll_interval': 0.1},
        daemon=True,
    ).start()
    print(f'[STREAM] http://{STREAM_HOST}:{STREAM_PORT}', file=sys.stderr, flush=True)
    return server, hub


class SysfsServo:
    PERIOD_NS = 20_000_000

    def __init__(self, chip_path, channel, initial_angle=90.0):
        self.pwm_dir = f'{chip_path}/pwm{channel}'
        if not os.path.exists(self.pwm_dir):
            with open(f'{chip_path}/export', 'w') as f:
                f.write(str(channel))
            for _ in range(30):
                if (os.access(f'{self.pwm_dir}/period', os.W_OK)
                        and os.access(f'{self.pwm_dir}/duty_cycle', os.W_OK)
                        and os.access(f'{self.pwm_dir}/enable', os.W_OK)):
                    break
                time.sleep(0.01)

        with open(f'{self.pwm_dir}/enable', 'w') as f:
            f.write('0')
        with open(f'{self.pwm_dir}/period', 'r') as f:
            cur_period = int(f.read().strip())
        if cur_period != self.PERIOD_NS:
            with open(f'{self.pwm_dir}/duty_cycle', 'w') as f:
                f.write('0')
            with open(f'{self.pwm_dir}/period', 'w') as f:
                f.write(str(self.PERIOD_NS))
        self.angle = initial_angle
        with open(f'{self.pwm_dir}/enable', 'w') as f:
            f.write('1')

    @property
    def angle(self):
        return self._angle

    @angle.setter
    def angle(self, value):
        value = clamp(float(value), 0.0, 180.0)
        duty_ns = int(1_000_000 + (value / 180.0) * 1_000_000)
        with open(f'{self.pwm_dir}/duty_cycle', 'w') as f:
            f.write(str(duty_ns))
        self._angle = value

    def detach(self):
        try:
            with open(f'{self.pwm_dir}/enable', 'w') as f:
                f.write('0')
        except OSError:
            pass

    def close(self):
        self.detach()


def init_servos():
    chip_path = '/sys/class/pwm/pwmchip0'
    if os.path.exists(chip_path):
        try:
            pan = SysfsServo(chip_path, 0, initial_angle=PAN_CENTER)
            tilt = SysfsServo(chip_path, 1, initial_angle=TILT_CENTER)
            print('[SERVO] Using Linux kernel hardware PWM', file=sys.stderr, flush=True)
            return pan, tilt
        except OSError as exc:
            print(f'[SERVO] Hardware PWM unavailable ({exc})', file=sys.stderr, flush=True)

    pin_factory = None
    try:
        with socket.create_connection(('127.0.0.1', 8888), timeout=0.05):
            pass
        from gpiozero.pins.pigpio import PiGPIOFactory
        pin_factory = PiGPIOFactory()
        print('[SERVO] Using pigpio hardware-timed PWM', file=sys.stderr, flush=True)
    except Exception:
        print('[SERVO] Using default gpiozero software PWM', file=sys.stderr, flush=True)

    pan = AngularServo(PAN_PIN, initial_angle=PAN_CENTER, min_angle=0, max_angle=180, pin_factory=pin_factory)
    tilt = AngularServo(TILT_PIN, initial_angle=TILT_CENTER, min_angle=0, max_angle=180, pin_factory=pin_factory)
    return pan, tilt


def lock_exposure_and_white_balance(picam2):
    meta = {}
    for _ in range(45):
        meta = picam2.capture_metadata()

    exposure = meta.get('ExposureTime')
    gain = meta.get('AnalogueGain')
    colour_gains = meta.get('ColourGains')

    lock = {'AeEnable': False}
    if exposure and gain:
        if LOCK_EXPOSURE_US is not None:
            max_gain = float(picam2.camera_controls['AnalogueGain'][1])
            lock['ExposureTime'] = int(LOCK_EXPOSURE_US)
            lock['AnalogueGain'] = float(clamp(gain * exposure / LOCK_EXPOSURE_US, 1.0, max_gain))
        else:
            lock['ExposureTime'] = int(exposure)
            lock['AnalogueGain'] = float(gain)
    if colour_gains:
        lock['AwbEnable'] = False
        lock['ColourGains'] = (float(colour_gains[0]), float(colour_gains[1]))

    picam2.set_controls(lock)
    print(f'[CAM] Locked: {lock}', file=sys.stderr, flush=True)


def init_camera():
    try:
        picam2 = Picamera2()
    except Exception as exc:
        raise RuntimeError(f'Kamera acilamadi: {exc}') from exc

    matching = [m for m in picam2.sensor_modes if tuple(m['size']) == SENSOR_SIZE]
    mode = matching[0] if matching else max(picam2.sensor_modes, key=lambda m: m['fps'])
    target_fps = min(TARGET_FPS, float(mode['fps']))
    print(f'[CAM] profile={CAM_PROFILE} mode={tuple(mode["size"])} fps={target_fps:.1f}',
          file=sys.stderr, flush=True)

    ctrl_cfg = {'FrameRate': target_fps}
    if hasattr(controls, 'draft') and hasattr(controls.draft, 'NoiseReductionModeEnum'):
        ctrl_cfg['NoiseReductionMode'] = controls.draft.NoiseReductionModeEnum.Fast

    config = picam2.create_video_configuration(
        main={'format': 'RGB888', 'size': (WIDTH, HEIGHT)},
        sensor={'output_size': mode['size'], 'bit_depth': mode['bit_depth']},
        buffer_count=6,
        queue=False,
        controls=ctrl_cfg,
    )
    picam2.configure(config)
    picam2.start()

    if 'AfMode' in picam2.camera_controls:
        if MANUAL_FOCUS_DIOPTERS is not None:
            picam2.set_controls({
                'AfMode': controls.AfModeEnum.Manual,
                'LensPosition': float(MANUAL_FOCUS_DIOPTERS),
            })
        else:
            af_ctrl = {'AfMode': controls.AfModeEnum.Continuous}
            if 'AfSpeed' in picam2.camera_controls:
                af_ctrl['AfSpeed'] = controls.AfSpeedEnum.Fast
            picam2.set_controls(af_ctrl)

    try:
        lock_exposure_and_white_balance(picam2)
    except Exception as exc:
        print(f'[WARN] Exposure/white balance lock failed: {exc}', file=sys.stderr, flush=True)

    return picam2, target_fps


def main():
    server = hub = None
    if STREAM_ENABLED:
        try:
            server, hub = start_stream_server()
        except OSError as exc:
            print(f'[WARN] Stream server baslatilamadi: {exc}', file=sys.stderr, flush=True)

    pan_servo, tilt_servo = init_servos()
    print(f'[GIMBAL] pan <- image {"xy"[PAN_AXIS]} error (dir {PAN_DIR:+d}, kp {PAN_KP:.2f}), '
          f'tilt <- image {"xy"[TILT_AXIS]} error (dir {TILT_DIR:+d}, kp {TILT_KP:.2f}), '
          f'tilt closed loop {"on" if TILT_CAMERA_MOVES else "off"}', file=sys.stderr, flush=True)
    pan_angle = last_written_pan = PAN_CENTER
    tilt_angle = last_written_tilt = TILT_CENTER
    pan_holding = tilt_holding = False
    smooth_err_x = smooth_err_y = 0.0
    pan_i = tilt_i = 0.0
    max_pan_i = MAX_I_DPS / PAN_KI if PAN_KI > 0 else 0.0
    max_tilt_i = MAX_I_DPS / TILT_KI if TILT_KI > 0 else 0.0
    was_tracking = False

    picam2, target_fps = init_camera()
    tracker = None
    last_time = None
    last_send = -math.inf
    last_servo = -math.inf
    last_stream = -math.inf
    last_debug = -math.inf
    last_err_x = last_err_y = 0.0
    last_err_time = -math.inf
    stat_frames = stat_track = 0
    stat_ex = stat_ey = 0.0
    reported_state = None
    fps = 0.0
    stream_interval = 1.0 / STREAM_FPS

    try:
        while True:
            request = picam2.capture_request()
            try:
                frame = request.make_array('main')
                ts_ns = request.get_metadata().get('SensorTimestamp')
            finally:
                request.release()

            now = ts_ns * 1e-9 if ts_ns is not None else time.monotonic()
            dt = (1.0 / target_fps) if last_time is None else max(now - last_time, 0.001)
            last_time = now
            fps = 1.0 / dt if fps == 0.0 else 0.9 * fps + 0.1 / dt

            if tracker is not None:
                if now - tracker.last_seen > GHOST_DURATION:
                    tracker = None
                else:
                    tracker.predict(dt)

            roi = compute_roi(tracker)
            candidates = detect(frame, roi)
            tracker, candidate, status = associate_and_update(tracker, candidates, now)

            stat_frames += 1
            if status == 'TRACKING' and tracker is not None:
                stat_track += 1
                stat_ex += abs(float(tracker.x[0]) - CENTER[0])
                stat_ey += abs(float(tracker.x[1]) - CENTER[1])

            if DEBUG_REJECTS and now - last_debug >= 2.0:
                last_debug = now
                track_ratio = stat_track / stat_frames if stat_frames else 0.0
                mean_ex = stat_ex / stat_track if stat_track else 0.0
                mean_ey = stat_ey / stat_track if stat_track else 0.0
                limits = ''
                if pan_angle <= PAN_MIN + 0.05 or pan_angle >= PAN_MAX - 0.05:
                    limits += ' PAN-AT-LIMIT'
                if tilt_angle <= TILT_MIN + 0.05 or tilt_angle >= TILT_MAX - 0.05:
                    limits += ' TILT-AT-LIMIT'
                print(f'[DBG] fps={fps:.1f} track={track_ratio:.0%} err=({mean_ex:.1f},{mean_ey:.1f})px '
                      f'pan={pan_angle:.1f} tilt={tilt_angle:.1f}{limits} {REJECTS}',
                      file=sys.stderr, flush=True)
                stat_frames = stat_track = 0
                stat_ex = stat_ey = 0.0
                for key in REJECTS:
                    REJECTS[key] = 0

            if now - last_servo >= SERVO_INTERVAL:
                servo_dt = SERVO_INTERVAL if last_servo == -math.inf else min(now - last_servo, 0.1)
                last_servo = now

                measured = tracker is not None and status == 'TRACKING'
                if measured:
                    last_err_x = float(tracker.x[0]) - CENTER[0]
                    last_err_y = float(tracker.x[1]) - CENTER[1]
                    last_err_time = now
                servo_track = measured or (
                    status == 'GHOST' and now - last_err_time <= SERVO_GHOST_HOLD
                )

                if servo_track:
                    raw_err_x = last_err_x
                    raw_err_y = last_err_y
                    if not was_tracking:
                        smooth_err_x = raw_err_x
                        smooth_err_y = raw_err_y
                        pan_i = tilt_i = 0.0
                        pan_holding = tilt_holding = False
                        was_tracking = True
                    else:
                        smooth_err_x = ERR_ALPHA * raw_err_x + (1.0 - ERR_ALPHA) * smooth_err_x
                        smooth_err_y = ERR_ALPHA * raw_err_y + (1.0 - ERR_ALPHA) * smooth_err_y

                    smooth_err = (smooth_err_x, smooth_err_y)
                    pan_err = smooth_err[PAN_AXIS]
                    tilt_err = smooth_err[TILT_AXIS]

                    if pan_holding:
                        if abs(pan_err) > DEADBAND_EXIT_PAN_PX:
                            pan_holding = False
                    elif abs(pan_err) <= DEADBAND_ENTER_PAN_PX:
                        pan_holding = True

                    if tilt_holding:
                        if abs(tilt_err) > DEADBAND_EXIT_TILT_PX:
                            tilt_holding = False
                    elif abs(tilt_err) <= DEADBAND_ENTER_TILT_PX:
                        tilt_holding = True

                    if GIMBAL_CLOSED_LOOP:
                        v_pan = v_tilt = 0.0
                        if measured and tracker.hits >= 6:
                            v_pan = float(tracker.x[2 + PAN_AXIS])
                            v_tilt = float(tracker.x[2 + TILT_AXIS])

                        if not pan_holding:
                            pan_rate = clamp(PAN_KP * pan_err + PAN_KI * pan_i + PAN_KD * v_pan,
                                             -MAX_SERVO_DPS, MAX_SERVO_DPS)
                            raw_pan = pan_angle + PAN_DIR * pan_rate * servo_dt
                            if PAN_MIN <= raw_pan <= PAN_MAX:
                                pan_i = clamp(pan_i + pan_err * servo_dt, -max_pan_i, max_pan_i)
                            pan_angle = clamp(raw_pan, PAN_MIN, PAN_MAX)
                        else:
                            pan_i *= 0.8

                        if not TILT_CAMERA_MOVES:
                            if not tilt_holding:
                                tilt_angle = clamp(TILT_CENTER + TILT_DIR * tilt_err / TILT_PX_PER_DEG,
                                                   TILT_MIN, TILT_MAX)
                        elif not tilt_holding:
                            tilt_rate = clamp(TILT_KP * tilt_err + TILT_KI * tilt_i + TILT_KD * v_tilt,
                                              -MAX_SERVO_DPS, MAX_SERVO_DPS)
                            raw_tilt = tilt_angle + TILT_DIR * tilt_rate * servo_dt
                            if TILT_MIN <= raw_tilt <= TILT_MAX:
                                tilt_i = clamp(tilt_i + tilt_err * servo_dt, -max_tilt_i, max_tilt_i)
                            tilt_angle = clamp(raw_tilt, TILT_MIN, TILT_MAX)
                        else:
                            tilt_i *= 0.8
                    else:
                        if not pan_holding:
                            pan_angle = clamp(PAN_CENTER + PAN_DIR * pan_err / PAN_PX_PER_DEG,
                                              PAN_MIN, PAN_MAX)
                        if not tilt_holding:
                            tilt_angle = clamp(TILT_CENTER + TILT_DIR * tilt_err / TILT_PX_PER_DEG,
                                               TILT_MIN, TILT_MAX)
                else:
                    was_tracking = False
                    pan_i = tilt_i = 0.0
                    if status == 'LOST' and RETURN_HOME_TIMEOUT is not None:
                        max_home_step = 60.0 * servo_dt
                        pan_angle += clamp(PAN_CENTER - pan_angle, -max_home_step, max_home_step)
                        tilt_angle += clamp(TILT_CENTER - tilt_angle, -max_home_step, max_home_step)

                if abs(pan_angle - last_written_pan) >= SERVO_MIN_STEP:
                    pan_servo.angle = pan_angle
                    last_written_pan = pan_angle
                if abs(tilt_angle - last_written_tilt) >= SERVO_MIN_STEP:
                    tilt_servo.angle = tilt_angle
                    last_written_tilt = tilt_angle

            pos = pixel(tracker.x) if tracker is not None else None
            if status == 'TRACKING' and pos is not None and inside(pos):
                if reported_state != 'TRACKING' or now - last_send >= SEND_INTERVAL:
                    print(f'{pos[0]},{pos[1]}', flush=True)
                    last_send = now
                reported_state = 'TRACKING'
            elif status == 'LOST':
                if reported_state != 'LOST':
                    print('LOST', flush=True)
                reported_state = 'LOST'

            if hub is not None and hub.has_clients and (now - last_stream >= stream_interval):
                last_stream = now
                if status != 'LOST' and tracker is not None:
                    speed = math.hypot(float(tracker.x[2]), float(tracker.x[3]))
                    rect = candidate[1] if candidate is not None else None
                    det_pt = pixel(candidate[0]) if candidate is not None else None
                    overlay = (status, fps, roi, pos, speed, rect, det_pt,
                               tracker.size, uncertainty(tracker.P), pan_angle, tilt_angle)
                else:
                    overlay = ('LOST', fps, roi, None, 0.0, None, None, None, None,
                               pan_angle, tilt_angle)
                hub.submit(frame.copy(), overlay)

    except KeyboardInterrupt:
        pass
    finally:
        if reported_state == 'TRACKING':
            print('LOST', flush=True)
        for motor in (pan_servo, tilt_servo):
            motor.detach()
            motor.close()
        if hub is not None:
            hub.stop()
        if server is not None:
            server.shutdown()
            server.server_close()
        picam2.stop()
        picam2.close()


if __name__ == '__main__':
    main()