import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest

spec = importlib.util.spec_from_file_location(
    'lio_blackbox', Path(__file__).resolve().parents[3] / 'tools' / 'lio_blackbox.py')
box = importlib.util.module_from_spec(spec)
spec.loader.exec_module(box)


class BlackBox(unittest.TestCase):
    def test_clock_pause_stale_bridge_and_recovery(self):
        with tempfile.TemporaryDirectory() as root:
            rec = box.Recorder(root, 0., lambda: ['test-snapshot'])
            for n in range(200):
                t = n * .5
                if not 20 <= n < 40:
                    rec.receive('/clock', n, t)
                    rec.receive('/Odometry', n, t)
                    rec.receive('/fastlio/odom', min(n, 140), t)
                rec.sample(t)
            files = list(Path(root).glob('*.jsonl'))
            self.assertEqual(len(files), 1)
            rows = [json.loads(line) for line in files[0].read_text().splitlines()]
            self.assertEqual(rows[0]['missing'], ['/fastlio/odom'])
            self.assertEqual(rows[1]['mono'], rows[0]['trigger'] - 60)
            self.assertEqual(rows[-1]['mono'], rows[0]['trigger'] + 15)
            self.assertIn({'processes': ['test-snapshot']}, rows)
            for key in box.ODOM:
                rec.receive(key, 201, 101)
            rec.sample(101)
            self.assertFalse(rec.latched)

    def test_cdr_header(self):
        for endian, code in (('<', 1), ('>', 0)):
            data = bytes([0, code, 0, 0]) + struct.pack(endian + 'iI', 12, 43)
            self.assertEqual(box.lidar_stamp(data), 12000000043)
        self.assertIsNone(box.lidar_stamp(b''))


if __name__ == '__main__':
    unittest.main()
