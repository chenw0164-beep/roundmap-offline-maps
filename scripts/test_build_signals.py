#!/usr/bin/env python3
"""Unit tests for ALS1 v2 compact signal-approach writer, reader, and polyline sampler."""

import tempfile
import unittest
from pathlib import Path

from build_signal_approaches import (
    read_als1_v2_nearby,
    sample_polyline_approach,
    write_als1_v2,
)


class TestBuildSignals(unittest.TestCase):
    def test_sample_and_write_readback_als1_v2(self):
        # Signal at (22.9055, 113.6650), road coming from south (22.9020, 113.6650) -> heading ~0 deg North
        pts = [(22.9055, 113.6650), (22.9020, 113.6650)]
        recs = sample_polyline_approach(pts, 22.9055, 113.6650, road_class=2)
        self.assertGreaterEqual(len(recs), 6)
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "china-signals.als1"
            cells, cnt, raw_bytes, sha = write_als1_v2(p, recs)
            self.assertGreaterEqual(cells, 1)
            self.assertEqual(cnt, len(recs))
            self.assertEqual(raw_bytes, p.stat().st_size)
            self.assertEqual(len(sha), 64)
            got = read_als1_v2_nearby(p, 22.9045, 113.6650)
            self.assertGreaterEqual(len(got), 6)
            # Heading should point North (~0 / 360 deg)
            hdg = got[0][4]
            self.assertTrue(hdg < 5.0 or hdg > 355.0, f"Expected north heading, got {hdg}")
            self.assertEqual(got[0][6], 2)


if __name__ == "__main__":
    unittest.main()
