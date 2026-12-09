"""Python çözücüyü dener; C'nin yazdığı dosyayı okuyarak iki tarafın uyumunu doğrular."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "groundstation"))

import protocol as p  # noqa: E402


class ProtocolTests(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(p.crc16(b"123456789"), 0x29B1)

    def test_roundtrip_split_with_sync_in_payload(self):
        data = p.encode(2, 513, b"\xaa\x55\x07")
        parser = p.Parser()
        frames = []
        for i in range(len(data)):
            frames += parser.feed(data[i:i + 1])
        self.assertEqual([(f.type, f.seq, f.payload) for f in frames], [(2, 513, b"\xaa\x55\x07")])

    def test_corrupt_frame_does_not_hide_next(self):
        bad = bytearray(p.encode(1, 1, b"abc"))
        bad[7] ^= 0x40
        parser = p.Parser()
        frames = parser.feed(b"\x00\xaa" + bytes(bad) + p.encode(1, 2, b"xyz"))
        self.assertEqual([f.seq for f in frames], [2])
        self.assertEqual(parser.crc_errors, 1)

    def test_lost_frames_across_wrap(self):
        parser = p.Parser()
        parser.feed(p.encode(1, 0xFFFE) + p.encode(1, 1))
        self.assertEqual(parser.lost_frames, 2)

    def test_reads_c_telemetry(self):
        path = ROOT / "build" / "telemetry.bin"
        if not path.exists():
            self.skipTest("once build.bat calistirilmali")
        parser = p.Parser()
        frames = parser.feed(path.read_bytes())
        self.assertEqual(len(frames), 6000)
        self.assertEqual((parser.crc_errors, parser.lost_frames), (0, 0))
        first, last = map(lambda f: p.decode_telemetry(f.payload), (frames[0], frames[-1]))
        self.assertEqual((first.time_ms, first.mode), (0, 0))
        self.assertEqual((last.time_ms, last.mode), (23996, 2))
        self.assertTrue(all(abs(p.decode_telemetry(f.payload).base_roll) < 12 for f in frames))


if __name__ == "__main__":
    unittest.main()
