#!/usr/bin/env python3
"""Unit tests for PCMAP001 writer, binary-search reader, and TMS->XYZ flip."""

import tempfile
import unittest
from pathlib import Path

from build_pcmap import ZOOM, read_pcmap_tile, tile_xyz_bounds, tms_y_to_xyz_y, write_pcmap


class TestBuildPcmap(unittest.TestCase):
    def test_write_and_binary_search_readback(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "guangdong.pcmap"
            # Unsorted input to verify writer sorts by key
            tiles = [
                ((13365 << ZOOM) | 7120, b"\x1f\x8bTILE_DONGGUAN"),
                ((13364 << ZOOM) | 7119, b"\x1f\x8bTILE_NW"),
                ((13366 << ZOOM) | 7121, b"\x1f\x8bTILE_SE"),
            ]
            nbytes, sha = write_pcmap(out, tiles, ZOOM)
            self.assertEqual(nbytes, out.stat().st_size)
            self.assertEqual(len(sha), 64)
            self.assertEqual(read_pcmap_tile(out, 13365, 7120), b"\x1f\x8bTILE_DONGGUAN")
            self.assertEqual(read_pcmap_tile(out, 13364, 7119), b"\x1f\x8bTILE_NW")
            self.assertEqual(read_pcmap_tile(out, 13366, 7121), b"\x1f\x8bTILE_SE")
            self.assertIsNone(read_pcmap_tile(out, 13365, 7121))

    def test_tms_to_xyz_and_dongguan_bounds(self):
        # Dongguan (22.9053, 113.6650) is inside XYZ tile (13365, 7120) at zoom 14
        min_lon, min_lat, max_lon, max_lat = tile_xyz_bounds(13365, 7120, ZOOM)
        self.assertTrue(min_lon <= 113.6650 <= max_lon)
        self.assertTrue(min_lat <= 22.9053 <= max_lat)
        self.assertEqual(tms_y_to_xyz_y(16383 - 7120, ZOOM), 7120)


if __name__ == "__main__":
    unittest.main()
