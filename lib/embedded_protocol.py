"""CRC-16 framed binary link used between the robot and the ground station.

Frame layout, little-endian multi-byte fields:
    [0xAA, 0x55] [MsgID:1] [Seq:2] [Len:2] [Payload:N] [CRC16-CCITT:2]
The CRC covers every byte before the CRC itself (magic included).
"""
import struct

MAGIC = b"\xAA\x55"
MAX_PAYLOAD = 8192

MSG_TELEMETRY_SUMMARY = 0x01
MSG_CAMERA_CHUNK = 0x02
MSG_COMMAND_VEL = 0x10
MSG_MORPH_REQ = 0x11
MSG_FAULT_INJECT = 0x12
MSG_MISSION_CTRL = 0x13
MSG_HEARTBEAT = 0x20

MORPH_TO_CODE = {
    "HEXAPOD_WALK": 1,
    "WHEEL_ROVER": 2,
    "STEALTH_CRAWL": 3,
    "SENTRY_GIMBAL": 4,
    "WAVE_GREET": 5,
}
CODE_TO_MORPH = {code: name for name, code in MORPH_TO_CODE.items()}

FAULT_TO_CODE = {
    "foot_sensor_dropout": 1,
    "depth_blackout": 2,
    "low_battery": 3,
}
CODE_TO_FAULT = {code: name for name, code in FAULT_TO_CODE.items()}


def crc16_ccitt(data, init=0xFFFF):
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no xorout."""
    crc = init & 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_frame(msg_id, seq, payload=b""):
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    body = MAGIC + bytes((msg_id & 0xFF,)) + struct.pack("<HH", seq & 0xFFFF, len(payload)) + payload
    return body + struct.pack("<H", crc16_ccitt(body))


def pack_velocity(seq, vx, vy, wz):
    return pack_frame(MSG_COMMAND_VEL, seq, struct.pack("<fff", float(vx), float(vy), float(wz)))


def pack_morph(seq, mode):
    code = MORPH_TO_CODE.get(mode)
    if code is None:
        raise ValueError("unknown morph mode")
    return pack_frame(MSG_MORPH_REQ, seq, struct.pack("<B", code))


def pack_fault(seq, name, enable=True):
    if name == "clear":
        return pack_frame(MSG_FAULT_INJECT, seq, struct.pack("<BB", 0, 0))
    code = FAULT_TO_CODE.get(name)
    if code is None:
        raise ValueError("unknown fault")
    return pack_frame(MSG_FAULT_INJECT, seq, struct.pack("<BB", code, 1 if enable else 0))


def pack_mission(seq, action):
    code = {"stop": 0, "start": 1, "estop": 2, "hunt": 3}.get(action)
    if code is None:
        raise ValueError("unknown mission action")
    return pack_frame(MSG_MISSION_CTRL, seq, struct.pack("<B", code))


def pack_heartbeat(seq, time_ms):
    return pack_frame(MSG_HEARTBEAT, seq, struct.pack("<I", int(time_ms) & 0xFFFFFFFF))


def camera_chunks(frame_id, blob, mtu=900):
    blob = bytes(blob)
    count = max(1, (len(blob) + mtu - 1) // mtu)
    chunks = []
    for index in range(count):
        piece = blob[index * mtu:(index + 1) * mtu]
        payload = struct.pack("<HHHI", frame_id & 0xFFFF, index, count, len(blob)) + piece
        chunks.append(payload)
    return chunks


def parse_camera_chunk(payload):
    frame_id, index, count, total = struct.unpack_from("<HHHI", payload)
    return frame_id, index, count, total, payload[10:]


class FrameDecoder:
    """Byte-stream decoder. Survives half packets, sticky packets, and bad CRCs."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_failures = 0
        self.frames = 0
        self.dropped = 0
        self._last_seq = {}

    def feed(self, data):
        self.buf.extend(data)
        found = []
        while True:
            start = self.buf.find(MAGIC)
            if start < 0:
                if self.buf and self.buf[-1] == MAGIC[0]:
                    del self.buf[:-1]
                else:
                    self.buf.clear()
                break
            if start:
                del self.buf[:start]
            if len(self.buf) < 9:
                break
            msg_id = self.buf[2]
            seq, length = struct.unpack_from("<HH", self.buf, 3)
            if length > MAX_PAYLOAD:
                self.crc_failures += 1
                del self.buf[0]
                continue
            total = 7 + length + 2
            if len(self.buf) < total:
                break
            body = bytes(self.buf[:total - 2])
            crc = struct.unpack_from("<H", self.buf, total - 2)[0]
            if crc16_ccitt(body) != crc:
                self.crc_failures += 1
                del self.buf[0]
                continue
            payload = bytes(self.buf[7:7 + length])
            previous = self._last_seq.get(msg_id)
            if previous is not None:
                gap = (seq - previous - 1) & 0xFFFF
                if 0 < gap < 1000:
                    self.dropped += gap
            self._last_seq[msg_id] = seq
            self.frames += 1
            found.append((msg_id, seq, payload))
            del self.buf[:total]
        return found


def decode_velocity(payload):
    return struct.unpack("<fff", payload[:12])


def decode_morph(payload):
    return CODE_TO_MORPH.get(payload[0])


def decode_fault(payload):
    code, enable = payload[0], payload[1]
    if code == 0:
        return "clear", False
    return CODE_TO_FAULT.get(code), bool(enable)


def decode_mission(payload):
    return {0: "stop", 1: "start", 2: "estop", 3: "hunt"}.get(payload[0])
