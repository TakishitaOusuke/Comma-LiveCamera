#!/usr/local/venv/bin/python
"""Live view + parking watch for the comma four (muse-services).

Serves MJPEG streams and snapshots from the road AND driver cameras over
the tailnet only (binds to the node's Tailscale IP). Also does parking
monitoring: while parked (offroad) and the toggle file
/data/muse-services/parkwatch.enabled exists, it watches the road camera
for motion with cheap frame differencing and saves event snapshots under
/data/muse-services/events/. (A toggle file, not a Param: openpilot's
Params rejects unregistered keys.)

Battery protection (the device must never drain the car battery):
  - A camera runs only while someone is watching it, or for parking watch.
  - The cameras deliberately do NOT stop on voltage: total energy is what
    matters, and stock power management already bounds it (30 Wh budget /
    MaxTimeOffroad / 11.8 V floor). Camera use only spends that fixed
    budget faster; it cannot exceed it. Voltage is logged every 10 min.
  - On-device auto-shutdown: parked (ignition off) voltage at or below
    12.2 V (about 50% charge) sustained for 3 minutes powers the whole
    device off from inside this service. No network needed; the external
    monitoring cron keeps a remote poweroff as a backup.
  - Nothing extends the stock offroad awake window; when stock power
    management puts the SoC to sleep, everything here stops with it.
  - Viewer-driven camera sessions are capped at 30 min (5 min cooldown).
Steady-state cost is kept low: stream/motion frames are converted at half
resolution; full-resolution conversion happens only on snapshot/event
demand, from the stored raw NV12 frame.
Offroad it wakes camerad via the stock IsDriverViewEnabled param and
restores the param when all cameras stop; onroad it touches nothing.
"""
import io
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, '/data/openpilot')
from openpilot.common.params import Params

def _detect_bind_ip():
    """Tailnet-only binding is a design rule: never expose this server on LAN.

    Override with the LIVE_VIEW_BIND env var, otherwise ask the bundled
    tailscaled for this device's tailnet IPv4 (retrying while it comes up).
    """
    env = os.environ.get('LIVE_VIEW_BIND')
    if env:
        return env
    import subprocess
    for _ in range(12):
        try:
            out = subprocess.check_output(
                ['/data/muse-services/tailscale/tailscale',
                 '--socket=/data/muse-services/tailscale/tailscaled.sock',
                 'ip', '-4'], timeout=10).decode().strip().splitlines()
            if out and out[0].strip():
                return out[0].strip()
        except Exception:
            pass
        time.sleep(5)
    raise RuntimeError('could not determine the tailnet IP; set LIVE_VIEW_BIND')


BIND_IP = _detect_bind_ip()
PORT = 8080
STREAM_FPS = 3
IDLE_OFF_S = 45           # a camera stops this long after its last viewer leaves
MAX_SESSION_S = 30 * 60   # hard cap on continuous viewer-driven running
COOLDOWN_S = 5 * 60
V_STOP = 12300            # mV: info flag only (cameras no longer stop on voltage)
V_RESUME = 12600          # mV: info flag only
V_AUTOSHUTDOWN = 12200    # mV: on-device auto-shutdown line (about 50% charge)
AUTOSHUTDOWN_SUSTAIN_S = 180  # low voltage must persist this long (ignition off)
EVENTS_DIR = '/data/muse-services/events'
MAX_EVENTS = 200
MOTION_PIXEL_DIFF = 25    # per-pixel luma change that counts as "changed"
MOTION_RATIO = 0.02       # >2% changed pixels = motion candidate
MOTION_FRAMES = 2         # consecutive candidates needed to fire an event
EVENT_COOLDOWN_S = 60
PARK_TOGGLE = '/data/muse-services/parkwatch.enabled'


def _planes(raw, w, h, stride, uv_off):
    import numpy as np
    raw = np.frombuffer(raw, dtype=np.uint8)
    y = raw[:stride * h].reshape((h, stride))[:, :w]
    uv = raw[uv_off: uv_off + stride * (h // 2)].reshape((h // 2, stride))[:, :w]
    return y, uv


def nv12_to_rgb_full(raw, w, h, stride, uv_off):
    import numpy as np
    from PIL import Image
    y, uv = _planes(raw, w, h, stride, uv_off)
    u = uv[:, 0::2].repeat(2, axis=0).repeat(2, axis=1)
    v = uv[:, 1::2].repeat(2, axis=0).repeat(2, axis=1)
    yuv = np.dstack([y, u, v]).astype(np.uint8)
    return Image.fromarray(yuv, 'YCbCr').convert('RGB')


def nv12_to_rgb_half(raw, w, h, stride, uv_off):
    import numpy as np
    from PIL import Image
    y, uv = _planes(raw, w, h, stride, uv_off)
    yh = y[0:h:2, 0:w:2]
    u = uv[:, 0::2]
    v = uv[:, 1::2]
    yuv = np.dstack([yh, u, v]).astype(np.uint8)
    return Image.fromarray(yuv, 'YCbCr').convert('RGB')


class Slot:
    """One camera stream (road / driver)."""

    def __init__(self, name, stype):
        self.name = name
        self.stype = stype
        self.client = None
        self.viewers = 0
        self.last_leave = 0.0
        self.started_at = 0.0
        self.small_jpeg = None
        self.gray = None
        self.raw = None        # (bytes, w, h, stride, uv_offset)
        self.ts = 0.0

    @property
    def running(self):
        return self.client is not None


class Camera:
    def __init__(self):
        from msgq.visionipc import VisionStreamType
        self.lock = threading.Lock()
        self.cond = threading.Condition()
        self.road = Slot('road', VisionStreamType.VISION_STREAM_ROAD)
        self.driver = Slot('driver', VisionStreamType.VISION_STREAM_DRIVER)
        self.slots = [self.road, self.driver]
        self.session_start = 0.0     # when the current camera-on period began
        self.cooldown_until = 0.0
        self.low_voltage = False
        self.voltage_mv = None
        self.park_enabled = False
        self.last_event_ts = 0.0
        self._stop = threading.Event()
        threading.Thread(target=self._loop, daemon=True).start()
        threading.Thread(target=self._voltage_loop, daemon=True).start()
        threading.Thread(target=self._motion_loop, daemon=True).start()

    # ---- viewer accounting -------------------------------------------------
    def join(self, slot):
        with self.lock:
            slot.viewers += 1

    def leave(self, slot):
        with self.lock:
            slot.viewers -= 1
            if slot.viewers <= 0:
                slot.viewers = 0
                slot.last_leave = time.time()

    def _slot_wanted(self, slot, park):
        with self.lock:
            if slot.viewers > 0:
                return True
            if slot is self.road and park:
                return True
            return slot.running and (time.time() - slot.last_leave < IDLE_OFF_S)

    # ---- voltage guard + log --------------------------------------------------
    def _log_voltage(self):
        try:
            path = '/data/muse-services/voltage.log'
            line = '%s %d low=%d road=%d driver=%d\n' % (
                time.strftime('%Y-%m-%d %H:%M:%S'), self.voltage_mv or 0,
                1 if self.low_voltage else 0,
                1 if self.road.running else 0, 1 if self.driver.running else 0)
            with open(path, 'a') as f:
                f.write(line)
            if os.path.getsize(path) > 10 * 1024 * 1024:
                with open(path) as f:
                    lines = f.readlines()
                with open(path, 'w') as f:
                    f.writelines(lines[-30240:])
        except Exception as e:
            print('voltage log error:', e, flush=True)

    def _voltage_loop(self):
        try:
            from cereal import messaging
            sm = messaging.SubMaster(['pandaStates'])
        except Exception as e:
            print('voltage guard unavailable:', e, flush=True)
            return
        last_log = 0.0
        low_since = None
        while True:
            try:
                sm.update(1000)
                if sm.updated.get('pandaStates'):
                    states = sm['pandaStates']
                    if len(states):
                        v = int(states[0].voltage)
                        self.voltage_mv = v
                        if v < 6000:
                            # Bench/USB power: the panda is not seeing the car
                            # 12 V line at all, so there is no car battery to
                            # protect and the guard does not apply.
                            self.low_voltage = False
                        elif v < V_STOP:
                            self.low_voltage = True
                        elif v > V_RESUME:
                            self.low_voltage = False
                        # On-device auto-shutdown: if the parked voltage sits
                        # at/below 12.2 V for 3 minutes with the ignition off,
                        # staying awake has no purpose left (the live camera
                        # and park watch are the only reasons to be awake),
                        # so power the whole device off. This runs entirely
                        # on the device: no network or external watcher needed.
                        # Bench power (<6 V) and driving (ignition on, and the
                        # alternator holds ~14 V anyway) can never trigger it.
                        ignition = bool(getattr(states[0], 'ignitionCan', False) or
                                        getattr(states[0], 'ignitionLine', False))
                        if 6000 < v <= V_AUTOSHUTDOWN and not ignition:
                            if low_since is None:
                                low_since = time.time()
                            elif time.time() - low_since >= AUTOSHUTDOWN_SUSTAIN_S:
                                print('auto-shutdown: voltage %d mV sustained, powering off' % v,
                                      flush=True)
                                try:
                                    with open('/data/muse-services/last_autoshutdown.json', 'w') as f:
                                        json.dump({'at': time.strftime('%Y-%m-%d %H:%M:%S'),
                                                   'voltage_mv': v}, f)
                                    self._log_voltage()
                                except Exception:
                                    pass
                                os.system('sudo -n poweroff')
                                return
                        else:
                            low_since = None
                if self.voltage_mv and time.time() - last_log >= 600:
                    last_log = time.time()
                    self._log_voltage()
            except Exception as e:
                print('voltage read error:', e, flush=True)
                time.sleep(5)

    # ---- motion detection (road camera) --------------------------------------
    def _motion_loop(self):
        import numpy as np
        prev = None
        streak = 0
        while not self._stop.is_set():
            time.sleep(0.5)
            with self.cond:
                gray, raw = self.road.gray, self.road.raw
            if gray is None or not self.park_enabled or not self.road.running:
                prev = None
                streak = 0
                continue
            if prev is not None and gray.shape == prev.shape:
                pm, cm = float(prev.mean()), float(gray.mean())
                adj = prev.astype(np.float32) * (cm / pm) if pm > 1 else prev.astype(np.float32)
                diff = np.abs(gray.astype(np.float32) - adj)
                ratio = float((diff > MOTION_PIXEL_DIFF).mean())
                if ratio > MOTION_RATIO:
                    streak += 1
                    if streak >= MOTION_FRAMES and time.time() - self.last_event_ts > EVENT_COOLDOWN_S:
                        self._save_event(raw, ratio)
                        self.last_event_ts = time.time()
                        streak = 0
                else:
                    streak = 0
            prev = gray

    def _save_event(self, raw, ratio):
        try:
            if raw is None:
                return
            data, w, h, stride, uv_off = raw
            img = nv12_to_rgb_full(data, w, h, stride, uv_off)
            os.makedirs(EVENTS_DIR, exist_ok=True)
            name = time.strftime('%Y%m%d-%H%M%S')
            d = os.path.join(EVENTS_DIR, name)
            os.makedirs(d, exist_ok=True)
            img.save(os.path.join(d, 'frame.jpg'), 'JPEG', quality=85)
            meta = {'time': name, 'motion_ratio': round(ratio, 4),
                    'voltage_mv': self.voltage_mv}
            with open(os.path.join(d, 'event.json'), 'w') as f:
                json.dump(meta, f)
            print('motion event saved', name, meta, flush=True)
            names = sorted(os.listdir(EVENTS_DIR))
            for old in names[:-MAX_EVENTS]:
                od = os.path.join(EVENTS_DIR, old)
                for fn in os.listdir(od):
                    os.unlink(os.path.join(od, fn))
                os.rmdir(od)
        except Exception as e:
            print('event save error:', e, flush=True)

    # ---- camera loop ---------------------------------------------------------
    def _loop(self):
        p = Params()
        we_enabled = False
        camerad_on = False
        while not self._stop.is_set():
            self.park_enabled = os.path.exists(PARK_TOGGLE)
            park = self.park_enabled and p.get_bool('IsOffroad')
            any_wanted = False
            any_running = any(s.running for s in self.slots)
            for slot in self.slots:
                want = self._slot_wanted(slot, park) and time.time() >= self.cooldown_until
                if want:
                    any_wanted = True
                    if not slot.running:
                        if not camerad_on:
                            if p.get_bool('IsOffroad') and not p.get_bool('IsDriverViewEnabled'):
                                p.put_bool('IsDriverViewEnabled', True)
                                we_enabled = True
                            time.sleep(3)  # camerad spin-up
                            camerad_on = True
                            self.session_start = time.time()
                        try:
                            from msgq.visionipc import VisionIpcClient
                            slot.client = VisionIpcClient('camerad', slot.stype, True)
                            # NEVER connect(True): the blocking connect waits in C
                            # while holding the GIL, so a stream that never comes
                            # up (e.g. the driver camera right after a drive)
                            # freezes every Python thread, including the HTTP
                            # accept loop. That wedged the whole server on
                            # 2026-12-01. Poll the non-blocking connect instead.
                            connected = False
                            for _ in range(10):
                                if slot.client.connect(False):
                                    connected = True
                                    break
                                time.sleep(0.5)
                            if not connected:
                                raise RuntimeError('visionipc connect failed')
                            slot.started_at = time.time()
                            print('camera started:', slot.name, flush=True)
                        except Exception as e:
                            print('camera start failed:', slot.name, e, flush=True)
                            slot.client = None
                            time.sleep(3)
                else:
                    if slot.running:
                        slot.client = None
                        print('camera stopped:', slot.name, flush=True)
            # session cap for viewer-driven running (park mode is exempt)
            if any_running and not park and self.session_start and (time.time() - self.session_start > MAX_SESSION_S):
                if any(s.viewers > 0 for s in self.slots):
                    self.cooldown_until = time.time() + COOLDOWN_S
                    print('session cap reached, cooldown', flush=True)
                for slot in self.slots:
                    slot.client = None
                any_running = False
            if not any_wanted and not any(s.running for s in self.slots):
                if we_enabled:
                    p.put_bool('IsDriverViewEnabled', False)
                    we_enabled = False
                camerad_on = False
                self.session_start = 0.0
            # grab frames
            grabbed = False
            for slot in self.slots:
                if not slot.running:
                    continue
                try:
                    b = slot.client.recv()
                except Exception:
                    b = None
                if b is None:
                    continue
                grabbed = True
                now = time.time()
                if now - slot.ts >= 0.2:
                    try:
                        import numpy as np
                        raw = (bytes(b.data), b.width, b.height, b.stride,
                               getattr(b, 'uv_offset', b.stride * b.height))
                        img = nv12_to_rgb_half(raw[0], raw[1], raw[2], raw[3], raw[4])
                        sbuf = io.BytesIO()
                        img.save(sbuf, 'JPEG', quality=70)
                        garr = None
                        if slot is self.road:
                            garr = np.asarray(img.convert('L').resize((336, 190))).copy()
                        with self.cond:
                            slot.raw = raw
                            slot.small_jpeg = sbuf.getvalue()
                            if garr is not None:
                                slot.gray = garr
                            slot.ts = now
                            self.cond.notify_all()
                    except Exception as e:
                        print('convert error:', slot.name, e, flush=True)
            if not grabbed:
                time.sleep(0.05)

    # ---- snapshots -------------------------------------------------------------
    def wait_snapshot(self, slot, timeout=20):
        """Join as a viewer, wait for a settled fresh raw frame, convert full-res."""
        self.join(slot)
        try:
            deadline = time.time() + timeout
            after = time.time() - 1.0
            with self.cond:
                while time.time() < deadline:
                    settle = slot.started_at + 2.5 if slot.started_at else 0
                    if slot.raw is not None and slot.ts > after and slot.ts >= settle:
                        raw = slot.raw
                        break
                    self.cond.wait(timeout=1.0)
                else:
                    raw = slot.raw
            if raw is None:
                return None
            data, w, h, stride, uv_off = raw
            img = nv12_to_rgb_full(data, w, h, stride, uv_off)
            buf = io.BytesIO()
            img.save(buf, 'JPEG', quality=85)
            return buf.getvalue()
        finally:
            self.leave(slot)


CAM = Camera()

PAGE = """<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>comma four live</title>
<style>body{background:#111;color:#ddd;font-family:sans-serif;margin:0;text-align:center}
img{width:100%;max-width:1000px}h3{margin:10px}a{color:#8ab}</style></head><body>
<h3>road camera</h3>
<img src="/stream">
<h3>driver camera</h3>
<img src="/stream-driver">
<p><a href="/snapshot.jpg">road snapshot</a> &middot; <a href="/snapshot-driver.jpg">driver snapshot</a> &middot; <a href="/events">parking events</a> &middot; <a href="/status">status</a></p>
</body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _stream(self, slot):
        CAM.join(slot)
        try:
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            last_sent = 0.0
            while True:
                with CAM.cond:
                    CAM.cond.wait(timeout=2.0)
                    data, ts = slot.small_jpeg, slot.ts
                if data is None or ts <= last_sent:
                    continue
                last_sent = ts
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n')
                self.wfile.write(data)
                self.wfile.write(b'\r\n')
                time.sleep(1.0 / STREAM_FPS)
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            CAM.leave(slot)

    def do_GET(self):
        if self.path == '/':
            self._send(200, 'text/html; charset=utf-8', PAGE.encode())
        elif self.path == '/status':
            v = CAM.voltage_mv
            lines = [
                'voltage: %s' % (('%.2f V' % (v / 1000.0)) if v else 'unknown'),
                'road: %s (viewers %d)' % ('running' if CAM.road.running else 'stopped', CAM.road.viewers),
                'driver: %s (viewers %d)' % ('running' if CAM.driver.running else 'stopped', CAM.driver.viewers),
                'voltage_under_12.3 (info only): %s' % CAM.low_voltage,
                'park_watch: %s' % CAM.park_enabled,
                'last_frame_age_s: %s' % (('%.1f' % (time.time() - CAM.road.ts)) if CAM.road.ts else 'none'),
            ]
            self._send(200, 'text/plain; charset=utf-8', ('\n'.join(lines) + '\n').encode())
        elif self.path == '/snapshot.jpg':
            jpg = CAM.wait_snapshot(CAM.road)
            if jpg is None:
                self.send_error(503, 'no frame (camera unavailable)')
                return
            self._send(200, 'image/jpeg', jpg)
        elif self.path == '/snapshot-driver.jpg':
            jpg = CAM.wait_snapshot(CAM.driver)
            if jpg is None:
                self.send_error(503, 'no frame (camera unavailable)')
                return
            self._send(200, 'image/jpeg', jpg)
        elif self.path == '/events':
            rows = []
            if os.path.isdir(EVENTS_DIR):
                for name in sorted(os.listdir(EVENTS_DIR), reverse=True):
                    rows.append('<p><a href="/events/%s/frame.jpg">%s</a></p>' % (name, name))
            html = '<!doctype html><html><head><meta charset=utf-8><title>events</title></head><body style="background:#111;color:#ddd;font-family:sans-serif">%s</body></html>' % ('\n'.join(rows) or '<p>no events yet</p>')
            self._send(200, 'text/html; charset=utf-8', html.encode())
        elif self.path.startswith('/events/') and self.path.endswith('/frame.jpg'):
            name = self.path.split('/')[2]
            path = os.path.join(EVENTS_DIR, name, 'frame.jpg')
            if os.path.isfile(path):
                with open(path, 'rb') as f:
                    self._send(200, 'image/jpeg', f.read())
            else:
                self.send_error(404)
        elif self.path == '/stream':
            self._stream(CAM.road)
        elif self.path == '/stream-driver':
            self._stream(CAM.driver)
        else:
            self.send_error(404)


def main():
    server = None
    while server is None:
        try:
            server = ThreadingHTTPServer((BIND_IP, PORT), Handler)
        except OSError as e:
            print('bind %s:%d failed (%s); retry in 5s (tailscale up?)' % (BIND_IP, PORT, e), flush=True)
            time.sleep(5)
    print('liveview on http://%s:%d' % (BIND_IP, PORT), flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
