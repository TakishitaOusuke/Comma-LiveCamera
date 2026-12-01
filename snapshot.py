#!/usr/local/venv/bin/python
"""Grab one color snapshot from the road camera (offroad OK).

Uses the stock IsDriverViewEnabled param to wake camerad, pulls a frame
from VisionIPC, converts NV12 -> RGB with numpy/PIL, saves a JPEG.
Restores the param afterwards. Part of /data/muse-services.
"""
import os
import sys
import time

sys.path.insert(0, '/data/openpilot')
from openpilot.common.params import Params

OUT_DIR = '/data/muse-services/snapshots'
SKIP_FRAMES = 12  # let auto-exposure settle after camerad starts


def nv12_to_rgb(buf):
    import numpy as np
    from PIL import Image
    w, h = buf.width, buf.height
    stride = getattr(buf, 'stride', w)
    raw = np.frombuffer(buf.data, dtype=np.uint8)
    y = raw[:stride * h].reshape((h, stride))[:, :w]
    uv_off = getattr(buf, 'uv_offset', stride * h)  # Y plane is padded (768 rows, not 760)
    uv = raw[uv_off: uv_off + stride * (h // 2)].reshape((h // 2, stride))[:, :w]
    u = uv[:, 0::2].repeat(2, axis=0).repeat(2, axis=1)
    v = uv[:, 1::2].repeat(2, axis=0).repeat(2, axis=1)
    yuv = np.dstack([y, u, v]).astype(np.uint8)
    return Image.fromarray(yuv, 'YCbCr').convert('RGB')


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    p = Params()
    was_on = p.get_bool('IsDriverViewEnabled')
    p.put_bool('IsDriverViewEnabled', True)
    try:
        time.sleep(5)
        from msgq.visionipc import VisionIpcClient, VisionStreamType
        c = VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_ROAD, True)
        if not c.connect(True):
            print('ERROR: visionipc connect failed')
            return 1
        buf = None
        deadline = time.time() + 20
        seen = 0
        while time.time() < deadline:
            b = c.recv()
            if b is None:
                time.sleep(0.2)
                continue
            seen += 1
            buf = b
            if seen > SKIP_FRAMES:
                break
        if buf is None:
            print('ERROR: no frame')
            return 1
        img = nv12_to_rgb(buf)
        ts = time.strftime('%Y%m%d-%H%M%S')
        path = os.path.join(OUT_DIR, 'snap-%s.jpg' % ts)
        img.save(path, quality=88)
        prev = os.path.join(OUT_DIR, 'preview-%s.jpg' % ts)
        img.resize((480, int(480 * img.height / img.width))).save(prev, quality=80)
        print('saved', path, os.path.getsize(path), 'bytes; preview', prev, os.path.getsize(prev), 'bytes')
        return 0
    finally:
        if not was_on:
            p.put_bool('IsDriverViewEnabled', False)


if __name__ == '__main__':
    sys.exit(main())
