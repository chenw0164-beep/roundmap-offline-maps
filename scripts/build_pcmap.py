#!/usr/bin/env python3
"""
Split a zoom-14 OpenMapTiles/Planetiler MBTiles database into 34 China provincial
PCMAP001 (.pcmap) offline vector tile archives + province-maps.json manifest.

PCMAP001 little-endian binary layout:
  Header (16 bytes):
    0..7   magic = b"PCMAP001"
    8..11  uint32 tile_count
    12..15 uint32 zoom (= 14)
  Index Table (tile_count * 16 bytes, sorted ascending by key):
    0..3   uint32 key = (xyz_x << 14) | xyz_y
    4..7   uint32 tile_byte_length
    8..15  uint64 file_offset
  Payload:
    Concatenated MVT .pbf tile blobs (typically gzip-compressed).
"""

import argparse
import datetime
import hashlib
import json
import math
import os
import sqlite3
import struct
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

MAGIC = b"PCMAP001"
ZOOM = 14
N_TILES = 1 << ZOOM
# Buffer ~5 km around each provincial boundary so cross-border roads & coastal islands never clip
BORDER_BUFFER_DEG = 0.045

# Standard GB/T 2260 order for all 34 provincial-level divisions
PROVINCE_SPECS: List[Tuple[str, str, str]] = [
    ("11", "beijing", "北京市"),
    ("12", "tianjin", "天津市"),
    ("13", "hebei", "河北省"),
    ("14", "shanxi", "山西省"),
    ("15", "neimenggu", "内蒙古自治区"),
    ("21", "liaoning", "辽宁省"),
    ("22", "jilin", "吉林省"),
    ("23", "heilongjiang", "黑龙江省"),
    ("31", "shanghai", "上海市"),
    ("32", "jiangsu", "江苏省"),
    ("33", "zhejiang", "浙江省"),
    ("34", "anhui", "安徽省"),
    ("35", "fujian", "福建省"),
    ("36", "jiangxi", "江西省"),
    ("37", "shandong", "山东省"),
    ("41", "henan", "河南省"),
    ("42", "hubei", "湖北省"),
    ("43", "hunan", "湖南省"),
    ("44", "guangdong", "广东省"),
    ("45", "guangxi", "广西壮族自治区"),
    ("46", "hainan", "海南省"),
    ("50", "chongqing", "重庆市"),
    ("51", "sichuan", "四川省"),
    ("52", "guizhou", "贵州省"),
    ("53", "yunnan", "云南省"),
    ("54", "xizang", "西藏自治区"),
    ("61", "shaanxi", "陕西省"),
    ("62", "gansu", "甘肃省"),
    ("63", "qinghai", "青海省"),
    ("64", "ningxia", "宁夏回族自治区"),
    ("65", "xinjiang", "新疆维吾尔自治区"),
    ("71", "taiwan", "台湾省"),
    ("81", "hongkong", "香港特别行政区"),
    ("82", "macau", "澳门特别行政区"),
]


def tile_xyz_bounds(x: int, y: int, zoom: int = ZOOM) -> Tuple[float, float, float, float]:
    """Return (min_lon, min_lat, max_lon, max_lat) WGS-84 bounds of an XYZ slippy tile."""
    n = float(1 << zoom)
    min_lon = (x / n) * 360.0 - 180.0
    max_lon = ((x + 1) / n) * 360.0 - 180.0
    max_lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * y / n))))
    min_lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * (y + 1) / n))))
    return min_lon, min_lat, max_lon, max_lat


def tms_y_to_xyz_y(tms_y: int, zoom: int = ZOOM) -> int:
    return (1 << zoom) - 1 - tms_y


def write_pcmap(path: Path, tiles: List[Tuple[int, bytes]], zoom: int = ZOOM) -> Tuple[int, str]:
    """
    Write sorted (key, data) tiles into a PCMAP001 binary file.
    Returns (file_bytes, sha256_hex).
    """
    tiles_sorted = sorted(tiles, key=lambda kv: kv[0])
    count = len(tiles_sorted)
    if count <= 0:
        raise ValueError(f"Refusing to write empty archive: {path}")

    header_and_index_size = 16 + count * 16
    offset = header_and_index_size
    index_chunks = []
    for key, blob in tiles_sorted:
        length = len(blob)
        if length <= 0 or length >= 2_097_153:
            raise ValueError(f"Invalid tile length {length} for key {key}")
        index_chunks.append(struct.pack("<IIQ", key, length, offset))
        offset += length

    h = hashlib.sha256()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    total_bytes = 0
    with open(tmp, "wb") as f:
        hdr = struct.pack("<8sII", MAGIC, count, zoom)
        f.write(hdr)
        h.update(hdr)
        total_bytes += len(hdr)

        for rec in index_chunks:
            f.write(rec)
            h.update(rec)
            total_bytes += len(rec)

        for _, blob in tiles_sorted:
            f.write(blob)
            h.update(blob)
            total_bytes += len(blob)

    os.replace(tmp, path)
    return total_bytes, h.hexdigest()


def read_pcmap_tile(path: Path, xyz_x: int, xyz_y: int) -> Optional[bytes]:
    """Reference PCMAP001 binary-search reader used for self-verification."""
    if not (0 <= xyz_x < N_TILES and 0 <= xyz_y < N_TILES):
        return None
    target_key = (xyz_x << ZOOM) | xyz_y
    with open(path, "rb") as f:
        hdr = f.read(16)
        if len(hdr) < 16:
            return None
        magic, count, zoom = struct.unpack("<8sII", hdr)
        if magic != MAGIC or zoom != ZOOM or count <= 0:
            raise ValueError("Invalid PCMAP001 header")
        lo, hi = 0, count - 1
        while lo <= hi:
            mid = (lo + hi) // 2
            f.seek(16 + mid * 16)
            key, length, offset = struct.unpack("<IIQ", f.read(16))
            if key < target_key:
                lo = mid + 1
            elif key > target_key:
                hi = mid - 1
            else:
                f.seek(offset)
                return f.read(length)
    return None


def load_province_geoms(geojson_path: Path):
    from shapely.geometry import shape

    with open(geojson_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    by_code = {}
    for feat in data.get("features", []):
        props = feat.get("properties", {})
        code = str(props.get("id", "")).strip()
        if not code:
            continue
        geom = shape(feat["geometry"]).buffer(BORDER_BUFFER_DEG)
        by_code[code] = geom

    provinces = []
    geoms = []
    for code, pid, name in PROVINCE_SPECS:
        geom = by_code.get(code)
        if geom is None:
            raise RuntimeError(f"Missing geometry for province {code} {name}")
        provinces.append((code, pid, name))
        geoms.append(geom)
    return provinces, geoms


def build_all(mbtiles_path: Path, geojson_path: Path, out_dir: Path, release_date: str) -> None:
    from shapely.geometry import box
    from shapely.strtree import STRtree

    provinces, geoms = load_province_geoms(geojson_path)
    tree = STRtree(geoms)
    out_dir.mkdir(parents=True, exist_ok=True)

    # First pass: read zoom-14 tiles from MBTiles and assign tile keys to intersecting provinces
    # Store tile indices (tms_x, tms_y) per province so RAM stays very small (< 200 MB)
    prov_keys: List[List[Tuple[int, int, int]]] = [[] for _ in provinces]
    conn = sqlite3.connect(f"file:{mbtiles_path}?mode=ro", uri=True)
    cur = conn.cursor()

    print(f"[build_pcmap] Indexing zoom-{ZOOM} tiles from {mbtiles_path} ...", flush=True)
    scanned = 0
    matched_links = 0
    for tile_col, tile_row in cur.execute(
        "SELECT tile_column, tile_row FROM tiles WHERE zoom_level = ?", (ZOOM,)
    ):
        scanned += 1
        xyz_x = int(tile_col)
        xyz_y = tms_y_to_xyz_y(int(tile_row), ZOOM)
        if not (0 <= xyz_x < N_TILES and 0 <= xyz_y < N_TILES):
            continue
        tb = box(*tile_xyz_bounds(xyz_x, xyz_y, ZOOM))
        hit_indices = tree.query(tb, predicate="intersects")
        key = (xyz_x << ZOOM) | xyz_y
        for idx in hit_indices:
            prov_keys[int(idx)].append((key, int(tile_col), int(tile_row)))
            matched_links += 1
        if scanned % 100_000 == 0:
            print(f"  scanned {scanned:,} tiles -> {matched_links:,} province links", flush=True)

    print(f"[build_pcmap] Indexed {scanned:,} tiles across {len(provinces)} provinces.", flush=True)

    release_tag = f"maps-{release_date}"
    manifest_provinces = []

    for idx, (code, pid, name) in enumerate(provinces):
        entries = prov_keys[idx]
        if not entries:
            print(f"  [WARN] No tiles matched {pid} ({name}), skipping!", flush=True)
            continue

        # Fetch blobs in sorted key order via SQLite PK lookup (zoom_level, tile_column, tile_row)
        entries.sort(key=lambda t: t[0])
        tiles_data: List[Tuple[int, bytes]] = []
        for key, col, row in entries:
            r = cur.execute(
                "SELECT tile_data FROM tiles WHERE zoom_level = ? AND tile_column = ? AND tile_row = ?",
                (ZOOM, col, row),
            ).fetchone()
            if r and r[0]:
                tiles_data.append((key, bytes(r[0])))

        out_file = out_dir / f"{pid}.pcmap"
        nbytes, sha256 = write_pcmap(out_file, tiles_data, ZOOM)

        # Spot-check binary-search readback on first, middle, and last tile
        for probe_idx in (0, len(tiles_data) // 2, len(tiles_data) - 1):
            probe_key, probe_blob = tiles_data[probe_idx]
            px = probe_key >> ZOOM
            py = probe_key & (N_TILES - 1)
            got = read_pcmap_tile(out_file, px, py)
            if got != probe_blob:
                raise RuntimeError(f"Readback verification failed for {out_file} tile ({px},{py})")

        print(
            f"  [{idx + 1:02d}/34] {name:<10s} ({pid:<12s}): "
            f"{len(tiles_data):6d} tiles | {nbytes / (1024 * 1024):6.2f} MB | sha256={sha256[:12]}...",
            flush=True,
        )
        manifest_provinces.append(
            {
                "id": pid,
                "name": name,
                "bytes": nbytes,
                "sha256": sha256,
            }
        )

    conn.close()

    if not manifest_provinces:
        raise RuntimeError("No provincial archives were produced!")

    manifest = {
        "schema": 1,
        "format": "PCMAP001",
        "zoom": ZOOM,
        "release": release_tag,
        "date": release_date,
        "provinces": manifest_provinces,
    }
    manifest_path = out_dir / "province-maps.json"
    with open(manifest_path, "w", encoding="utf-8") as f:
        json.dump(manifest, f, ensure_ascii=False, indent=2)
        f.write("\n")

    total_mb = sum(p["bytes"] for p in manifest_provinces) / (1024 * 1024)
    print(
        f"[build_pcmap] Done! Wrote {len(manifest_provinces)} provinces "
        f"({total_mb:.1f} MB total) + {manifest_path}",
        flush=True,
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Build provincial PCMAP001 offline archives from zoom-14 MBTiles")
    ap.add_argument("--mbtiles", required=True, type=Path)
    ap.add_argument("--geojson", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--date", default=datetime.date.today().isoformat(), help="YYYY-MM-DD release date")
    args = ap.parse_args()

    build_all(args.mbtiles, args.geojson, args.out, args.date)
    return 0


if __name__ == "__main__":
    sys.exit(main())
