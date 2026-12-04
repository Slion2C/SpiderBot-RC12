"""Lightweight beacon detector for the 320x200 BGRA recon camera.

Red rescue beacons are preferred. Orange clearance-gate tape is reported when
no red cluster is present. NumPy is used only when it is already installed.
"""
import struct
import zlib


def _classify(red, green, blue):
    peak = red if red >= green and red >= blue else (green if green >= blue else blue)
    floor = red if red <= green and red <= blue else (green if green <= blue else blue)
    if peak <= 0:
        return None
    saturation = (peak - floor) / peak
    if saturation <= 0.45:
        return None
    if red > 150 and red > green + 40 and red > blue + 40:
        return "red"
    if red > 160 and green > 70 and blue < 90 and red > blue + 60 and green > blue + 20:
        return "orange"
    return None


def _result(width, height, hits, color):
    if not hits:
        return {
            "detected": False, "cx_norm": 0.0, "cy_norm": 0.0, "area_ratio": 0.0,
            "bbox": None, "confidence": 0.0, "color": None,
        }
    count = len(hits)
    sx = sy = 0.0
    min_x = min_y = 10 ** 9
    max_x = max_y = -1
    for x, y in hits:
        sx += x
        sy += y
        if x < min_x:
            min_x = x
        if y < min_y:
            min_y = y
        if x > max_x:
            max_x = x
        if y > max_y:
            max_y = y
    cx = sx / count
    cy = sy / count
    area = count / float(width * height)
    confidence = min(1.0, count / 350.0) * (0.55 + 0.45 * min(1.0, area / 0.01))
    return {
        "detected": True,
        "cx_norm": (cx - (width - 1) / 2.0) / (width / 2.0),
        "cy_norm": (cy - (height - 1) / 2.0) / (height / 2.0),
        "area_ratio": area,
        "bbox": [int(min_x), int(min_y), int(max_x - min_x + 1), int(max_y - min_y + 1)],
        "confidence": confidence,
        "color": color,
    }


def _detect_python(raw, width, height):
    red_hits = []
    orange_hits = []
    stride = width * 4
    for y in range(height):
        row = y * stride
        for x in range(width):
            i = row + x * 4
            kind = _classify(raw[i + 2], raw[i + 1], raw[i])
            if kind == "red":
                red_hits.append((x, y))
            elif kind == "orange":
                orange_hits.append((x, y))
    if len(red_hits) >= 12:
        return _result(width, height, red_hits, "red")
    if len(orange_hits) >= 12:
        return _result(width, height, orange_hits, "orange")
    return _result(width, height, (), None)


def _detect_numpy(raw, width, height, np):
    image = np.frombuffer(raw, dtype=np.uint8)
    if image.size < width * height * 4:
        return _result(width, height, (), None)
    image = image[:width * height * 4].reshape(height, width, 4)
    blue = image[:, :, 0].astype(np.int16)
    green = image[:, :, 1].astype(np.int16)
    red = image[:, :, 2].astype(np.int16)
    peak = np.maximum(np.maximum(red, green), blue)
    floor = np.minimum(np.minimum(red, green), blue)
    saturation = np.where(peak > 0, (peak - floor) / np.maximum(peak, 1), 0)
    red_mask = (saturation > 0.45) & (red > 150) & (red > green + 40) & (red > blue + 40)
    orange_mask = ((saturation > 0.45) & (red > 160) & (green > 70) & (blue < 90)
                   & (red > blue + 60) & (green > blue + 20) & ~red_mask)
    if int(red_mask.sum()) >= 12:
        ys, xs = np.nonzero(red_mask)
        color = "red"
    elif int(orange_mask.sum()) >= 12:
        ys, xs = np.nonzero(orange_mask)
        color = "orange"
    else:
        return _result(width, height, (), None)
    return _result(width, height, list(zip(xs.tolist(), ys.tolist())), color)


def detect_beacon(frame, width=320, height=200):
    if not frame:
        return _result(width, height, (), None)
    raw = frame if isinstance(frame, (bytes, bytearray)) else bytes(frame)
    try:
        import numpy as np
    except ImportError:
        return _detect_python(raw, width, height)
    return _detect_numpy(raw, width, height, np)


def encode_png(bgra, width, height):
    """Minimal RGB PNG so the ground station can show a frame without Pillow."""
    raw = bgra if isinstance(bgra, (bytes, bytearray)) else bytes(bgra)

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    try:
        import numpy as np
        arr = np.frombuffer(raw, dtype=np.uint8)[:width * height * 4].reshape(height, width, 4)
        rgb = arr[:, :, 2::-1]
        scanlines = np.empty((height, 1 + width * 3), dtype=np.uint8)
        scanlines[:, 0] = 0
        scanlines[:, 1:] = rgb.reshape(height, width * 3)
        payload = scanlines.tobytes()
    except ImportError:
        rows = []
        stride = width * 4
        for y in range(height):
            base = y * stride
            row = bytearray(1 + width * 3)
            for x in range(width):
                i = base + x * 4
                o = 1 + x * 3
                row[o] = raw[i + 2]
                row[o + 1] = raw[i + 1]
                row[o + 2] = raw[i]
            rows.append(row)
        payload = b"".join(rows)
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(payload, 1)) + chunk(b"IEND", b"")
