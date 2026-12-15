"""Hunt mission action (3) over the framed link. No Webots."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

from embedded_protocol import (
    MSG_MISSION_CTRL, FrameDecoder, decode_mission, pack_mission,
)


class HuntLinkTests(unittest.TestCase):
    def test_pack_mission_hunt_uses_code_3_and_one_byte_payload(self):
        frame = pack_mission(1, "hunt")
        self.assertEqual(frame[0:2], b"\xAA\x55")
        self.assertEqual(frame[2], MSG_MISSION_CTRL)
        self.assertEqual(frame[7], 3)
        self.assertEqual(frame[5:7], b"\x01\x00")
        self.assertEqual(len(frame), 10)
        self.assertEqual(decode_mission(frame[7:8]), "hunt")

    def test_unknown_mission_action_and_invalid_code_are_rejected(self):
        with self.assertRaises(ValueError):
            pack_mission(1, "bogus")
        self.assertIsNone(decode_mission(b"\x04"))
        self.assertIsNone(decode_mission(b"\x09"))

    def test_full_frame_crc_roundtrip(self):
        decoder = FrameDecoder()
        found = decoder.feed(pack_mission(1, "hunt"))
        self.assertEqual(len(found), 1)
        msg_id, seq, payload = found[0]
        self.assertEqual(msg_id, MSG_MISSION_CTRL)
        self.assertEqual(seq, 1)
        self.assertEqual(payload, b"\x03")
        self.assertEqual(len(payload), 1)
        self.assertEqual(decode_mission(payload), "hunt")
        self.assertEqual(decoder.crc_failures, 0)
        self.assertEqual(decoder.frames, 1)

    def test_hunt_frame_mixed_with_start_and_stop(self):
        blob = pack_mission(1, "start") + pack_mission(2, "hunt") + pack_mission(3, "stop")
        decoder = FrameDecoder()
        found = decoder.feed(blob)
        self.assertEqual(
            [(msg_id, seq) for msg_id, seq, _payload in found],
            [(MSG_MISSION_CTRL, 1), (MSG_MISSION_CTRL, 2), (MSG_MISSION_CTRL, 3)],
        )
        self.assertEqual([payload[0] for _msg, _seq, payload in found], [1, 3, 0])
        self.assertEqual(
            [decode_mission(payload) for _msg, _seq, payload in found],
            ["start", "hunt", "stop"],
        )
        self.assertEqual(decoder.crc_failures, 0)
        self.assertEqual(decoder.dropped, 0)


if __name__ == "__main__":
    unittest.main()
