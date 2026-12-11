#!/usr/bin/env python3
"""
Extract all nationwide China + Taiwan OSM `highway=traffic_signals` road approaches
from an OSM PBF file into a compact ALS1 v2 binary spatial index (`china-signals.als1`
and `china-signals.als1.gz` + `signals-meta.json`).

ALS1 v2 little-endian binary layout:
  Header (24 bytes):
    0..3   magic = b"ALS1"
    4..5   uint16 version = 2
    6..7   uint16 flags = 0 (WGS-84)
    8..11  int32 cellSizeE5 (= 500, ~550m grid)
    12..15 int32 cellCount
    16..19 int32 recordCount
    20..23 int32 reserved = 0
  Cell Index (cellCount * 16 bytes, sorted ascending by signed int64 cellKey):
    0..7   int64 cellKey = (latCell << 32) | (lonCell & 0xFFFFFFFF)
    8..11  int32 byteOffset (relative to recordsStart)
    12..15 int32 recordCount
  Records (12 bytes each, relative to cell origin (latCell*cellSizeE5, lonCell*cellSizeE5)):
    0..1   int16 signalLatDeltaE5
    2..3   int16 signalLonDeltaE5
    4..5   int16 sampleLatDeltaE5
    6..7   int16 sampleLonDeltaE5
    8..9   uint16 headingTenths (0..3599)
    10..11 uint16 distAndClass = (distM & 0x0FFF) | ((roadClass & 0x03) << 12)
"""

import argparse
import datetime
import gzip
import hashlib
import json
import math
import os
import struct
import sys
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

MAGIC = b"ALS1"
VERSION_V2 = 2
CELL_SIZE_E5 = 500
RECORD_BYTES_V2 = 12
SAMPLE_DISTANCES_M = (20.0, 70.0, 120.0, 170.0, 220.0, 270.0, 320.0)
MAX_SAMPLE_DIST_M = 360.0

ROAD_CLASS_MAP: Dict[str, int] = {
    "motorway": 3,
    "trunk": 3,
    "primary": 3,
    "motorway_link": 2,
    "trunk_link": 2,
    "primary_link": 2,
    "secondary": 2,
    "secondary_link": 1,
    "tertiary": 1,
    "tertiary_link": 1,
    "unclassified": 0,
    "residential": 0,
    "living_street": 0,
}


def cell_coord(coord_e5: int, cell_size_e5: int = CELL_SIZE_E5) -> int:
    return math.floor(coord_e5 / float(cell_size_e5))


def cell_key(lat_cell: int, lon_cell: int) -> int:
    return (lat_cell << 32) | (lon_cell & 0xFFFFFFFF)


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp * 0.5) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl * 0.5) ** 2
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def sample_polyline_approach(
    pts: List[Tuple[float, float]],
    sig_lat: float,
    sig_lon: float,
    road_class: int,
) -> List[Tuple[int, int, int, int, int, int, int]]:
    """
    Walk backward along `pts` starting from the signal node `pts[0] == (sig_lat, sig_lon)`
    away from the intersection, emitting approach samples where vehicle heading points
    back toward the signal.
    Returns list of (sLatE5, sLonE5, aLatE5, aLonE5, hdgTenths, distM, roadClass).
    """
    if len(pts) < 2:
        return []
    out = []
    sig_lat_e5 = int(round(sig_lat * 1e5))
    sig_lon_e5 = int(round(sig_lon * 1e5))
    cum = 0.0
    target_idx = 0
    for i in range(len(pts) - 1):
        lat0, lon0 = pts[i]
        lat1, lon1 = pts[i + 1]
        seg_len = haversine_m(lat0, lon0, lat1, lon1)
        if seg_len < 0.5:
            continue
        # Vehicle travels from (lat1, lon1) toward (lat0, lon0)
        hdg = bearing_deg(lat1, lon1, lat0, lon0)
        hdg_tenths = int(round(hdg * 10.0)) % 3600
        while target_idx < len(SAMPLE_DISTANCES_M):
            td = SAMPLE_DISTANCES_M[target_idx]
            if td > cum + seg_len:
                break
            frac = (td - cum) / seg_len
            a_lat = lat0 + (lat1 - lat0) * frac
            a_lon = lon0 + (lon1 - lon0) * frac
            out.append(
                (
                    sig_lat_e5,
                    sig_lon_e5,
                    int(round(a_lat * 1e5)),
                    int(round(a_lon * 1e5)),
                    hdg_tenths,
                    int(round(td)),
                    road_class,
                )
            )
            target_idx += 1
        cum += seg_len
        if cum >= MAX_SAMPLE_DIST_M or target_idx >= len(SAMPLE_DISTANCES_M):
            break
    return out


def write_als1_v2(
    path: Path,
    records: List[Tuple[int, int, int, int, int, int, int]],
    cell_size_e5: int = CELL_SIZE_E5,
) -> Tuple[int, int, int, str]:
    """
    Write ALS1 v2 compact spatial grid file.
    Returns (cell_count, record_count, raw_bytes, raw_sha256).
    """
    cells: Dict[int, List[Tuple[int, int, int, int, int, int, int]]] = defaultdict(list)
    seen = set()
    for rec in records:
        s_lat, s_lon, a_lat, a_lon, hdg_t, dist_m, rc = rec
        lc = cell_coord(a_lat, cell_size_e5)
        rc_lon = cell_coord(a_lon, cell_size_e5)
        orig_lat = lc * cell_size_e5
        orig_lon = rc_lon * cell_size_e5
        ds_lat = s_lat - orig_lat
        ds_lon = s_lon - orig_lon
        da_lat = a_lat - orig_lat
        da_lon = a_lon - orig_lon
        if not (-32767 <= ds_lat <= 32767 and -32767 <= ds_lon <= 32767 and
                -32767 <= da_lat <= 32767 and -32767 <= da_lon <= 32767):
            continue
        # Deduplicate overlapping approaches at the same intersection & heading bucket
        dedup_key = (lc, rc_lon, s_lat // 3, s_lon // 3, dist_m // 25, (hdg_t // 150) % 24)
        if dedup_key in seen:
            continue
        seen.add(dedup_key)
        k = cell_key(lc, rc_lon)
        cells[k].append((ds_lat, ds_lon, da_lat, da_lon, hdg_t, dist_m, rc))

    sorted_keys = sorted(cells.keys())
    cell_count = len(sorted_keys)
    total_records = sum(len(cells[k]) for k in sorted_keys)
    if total_records <= 0:
        raise ValueError("Refusing to write empty ALS1 v2 file")

    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    h = hashlib.sha256()
    raw_bytes = 0

    with open(tmp, "wb") as f:
        hdr = struct.pack("<4sHHiiii", MAGIC, VERSION_V2, 0, cell_size_e5, cell_count, total_records, 0)
        f.write(hdr)
        h.update(hdr)
        raw_bytes += len(hdr)

        offset = 0
        for k in sorted_keys:
            cnt = len(cells[k])
            idx_rec = struct.pack("<qii", k, offset, cnt)
            f.write(idx_rec)
            h.update(idx_rec)
            raw_bytes += len(idx_rec)
            offset += cnt * RECORD_BYTES_V2

        for k in sorted_keys:
            for ds_lat, ds_lon, da_lat, da_lon, hdg_t, dist_m, rc in cells[k]:
                dist_cls = (min(dist_m, 4095) & 0x0FFF) | ((rc & 0x03) << 12)
                blob = struct.pack("<hhhhHH", ds_lat, ds_lon, da_lat, da_lon, hdg_t % 3600, dist_cls)
                f.write(blob)
                h.update(blob)
                raw_bytes += len(blob)

    os.replace(tmp, path)
    return cell_count, total_records, raw_bytes, h.hexdigest()


def read_als1_v2_nearby(path: Path, lat: float, lon: float) -> List[Tuple[float, float, float, float, float, int, int]]:
    """Reference ALS1 v2 binary-search reader for self-verification."""
    out = []
    with open(path, "rb") as f:
        hdr = f.read(24)
        magic, ver, _, cell_size_e5, cell_count, _rec_cnt, _ = struct.unpack("<4sHHiiii", hdr)
        assert magic == MAGIC and ver == VERSION_V2
        records_start = 24 + cell_count * 16
        c_lat = cell_coord(int(round(lat * 1e5)), cell_size_e5)
        c_lon = cell_coord(int(round(lon * 1e5)), cell_size_e5)

        for dl in (-1, 0, 1):
            for dr in (-1, 0, 1):
                lc, rc = c_lat + dl, c_lon + dr
                target = cell_key(lc, rc)
                lo, hi = 0, cell_count - 1
                found = None
                while lo <= hi:
                    mid = (lo + hi) // 2
                    f.seek(24 + mid * 16)
                    k, off, cnt = struct.unpack("<qii", f.read(16))
                    if k < target:
                        lo = mid + 1
                    elif k > target:
                        hi = mid - 1
                    else:
                        found = (off, cnt)
                        break
                if found:
                    off, cnt = found
                    f.seek(records_start + off)
                    buf = f.read(cnt * RECORD_BYTES_V2)
                    orig_lat = lc * cell_size_e5
                    orig_lon = rc * cell_size_e5
                    for i in range(cnt):
                        ds_lat, ds_lon, da_lat, da_lon, hdg_t, dist_cls = struct.unpack_from(
                            "<hhhhHH", buf, i * RECORD_BYTES_V2
                        )
                        out.append(
                            (
                                (orig_lat + ds_lat) / 1e5,
                                (orig_lon + ds_lon) / 1e5,
                                (orig_lat + da_lat) / 1e5,
                                (orig_lon + da_lon) / 1e5,
                                hdg_t / 10.0,
                                dist_cls & 0x0FFF,
                                (dist_cls >> 12) & 0x03,
                            )
                        )
    return out


def extract_from_pbf(pbf_path: Path, out_dir: Path, release_date: str) -> None:
    import osmium

    # Pass 1: find all highway=traffic_signals node IDs (+ optional direction tag)
    signal_dirs: Dict[int, str] = {}

    class SignalNodePass(osmium.SimpleHandler):
        def node(self, n):
            if n.tags.get("highway") == "traffic_signals":
                d = n.tags.get("traffic_signals:direction", "") or n.tags.get("direction", "")
                signal_dirs[n.id] = d

    print(f"[build_signals] Pass 1: scanning signal nodes in {pbf_path} ...", flush=True)
    SignalNodePass().apply_file(str(pbf_path), locations=False)
    print(f"[build_signals] Found {len(signal_dirs):,} traffic_signals nodes.", flush=True)

    # Pass 2: collect drivable ways referencing any signal node + needed node IDs
    matched_ways: List[Tuple[int, int, List[int]]] = []  # (road_class, oneway_mode, [nids])
    needed_nids: Set[int] = set()

    class RoadWayPass(osmium.SimpleHandler):
        def way(self, w):
            hw = w.tags.get("highway")
            if not hw:
                return
            rc = ROAD_CLASS_MAP.get(hw)
            if rc is None:
                return
            nids = [n.ref for n in w.nodes]
            if len(nids) < 2:
                return
            has_sig = False
            for nid in nids:
                if nid in signal_dirs:
                    has_sig = True
                    break
            if not has_sig:
                return
            ow = w.tags.get("oneway", "")
            junc = w.tags.get("junction", "")
            if ow in ("yes", "1", "true") or hw in ("motorway", "motorway_link") or junc == "roundabout":
                ow_mode = 1   # forward only
            elif ow in ("-1", "reverse"):
                ow_mode = -1  # backward only
            else:
                ow_mode = 0   # bidirectional
            matched_ways.append((rc, ow_mode, nids))
            needed_nids.update(nids)

    print("[build_signals] Pass 2: scanning drivable ways touching signal nodes ...", flush=True)
    RoadWayPass().apply_file(str(pbf_path), locations=False)
    print(
        f"[build_signals] Matched {len(matched_ways):,} ways ({len(needed_nids):,} unique nodes).",
        flush=True,
    )

    # Pass 3: load coordinates ONLY for needed_nids
    coords: Dict[int, Tuple[float, float]] = {}

    class CoordPass(osmium.SimpleHandler):
        def node(self, n):
            if n.id in needed_nids and n.location.valid():
                coords[n.id] = (n.location.lat, n.location.lon)

    print("[build_signals] Pass 3: loading coordinates for matched road nodes ...", flush=True)
    CoordPass().apply_file(str(pbf_path), locations=False)
    print(f"[build_signals] Loaded {len(coords):,} node coordinates.", flush=True)

    # Generate approach samples
    all_records: List[Tuple[int, int, int, int, int, int, int]] = []
    valid_signal_ids: Set[int] = set()
    for rc, ow_mode, nids in matched_ways:
        pts: List[Optional[Tuple[float, float]]] = [coords.get(nid) for nid in nids]
        for idx, nid in enumerate(nids):
            if nid not in signal_dirs:
                continue
            sp = pts[idx]
            if sp is None:
                continue
            sig_lat, sig_lon = sp
            sdir = signal_dirs[nid]
            allow_fwd = (ow_mode != -1) and (sdir != "backward")
            allow_bwd = (ow_mode != 1) and (sdir != "forward")

            # Forward travel (0 -> idx): walk backward from idx to 0
            if allow_fwd and idx > 0:
                back_pts: List[Tuple[float, float]] = []
                for j in range(idx, -1, -1):
                    p = pts[j]
                    if p is None:
                        break
                    back_pts.append(p)
                recs = sample_polyline_approach(back_pts, sig_lat, sig_lon, rc)
                if recs:
                    all_records.extend(recs)
                    valid_signal_ids.add(nid)

            # Backward travel (end -> idx): walk forward from idx to end
            if allow_bwd and idx < len(nids) - 1:
                fwd_pts: List[Tuple[float, float]] = []
                for j in range(idx, len(nids)):
                    p = pts[j]
                    if p is None:
                        break
                    fwd_pts.append(p)
                recs = sample_polyline_approach(fwd_pts, sig_lat, sig_lon, rc)
                if recs:
                    all_records.extend(recs)
                    valid_signal_ids.add(nid)

    out_dir.mkdir(parents=True, exist_ok=True)
    als_path = out_dir / "china-signals.als1"
    cell_count, rec_count, raw_bytes, raw_sha = write_als1_v2(als_path, all_records)

    # Also emit gzip-compressed bundle for compact APK embedding & OTA download
    gz_path = out_dir / "china-signals.als1.gz"
    with open(als_path, "rb") as src, gzip.open(gz_path, "wb", compresslevel=9) as dst:
        while True:
            chunk = src.read(65536)
            if not chunk:
                break
            dst.write(chunk)
    gz_bytes = gz_path.stat().st_size
    gz_sha = hashlib.sha256(gz_path.read_bytes()).hexdigest()

    # Spot-check Dongguan area readback (22.9053, 113.6650)
    dg_hits = read_als1_v2_nearby(als_path, 22.9053, 113.6650)
    bj_hits = read_als1_v2_nearby(als_path, 39.9042, 116.4074)
    print(
        f"[build_signals] Done! signals={len(valid_signal_ids):,} cells={cell_count:,} "
        f"records={rec_count:,} raw={raw_bytes/(1024*1024):.2f}MB gz={gz_bytes/(1024*1024):.2f}MB "
        f"dongguan_nearby={len(dg_hits)} beijing_nearby={len(bj_hits)}",
        flush=True,
    )

    meta = {
        "schema": 1,
        "format": "ALS1v2",
        "release": f"maps-{release_date}",
        "date": release_date,
        "signalCount": len(valid_signal_ids),
        "cellCount": cell_count,
        "recordCount": rec_count,
        "rawBytes": raw_bytes,
        "rawSha256": raw_sha,
        "gzBytes": gz_bytes,
        "gzSha256": gz_sha,
    }
    meta_path = out_dir / "signals-meta.json"
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
        f.write("\n")


def main() -> int:
    ap = argparse.ArgumentParser(description="Build nationwide China+Taiwan ALS1 v2 traffic-signal approach index")
    ap.add_argument("--pbf", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--date", default=datetime.date.today().isoformat())
    args = ap.parse_args()
    extract_from_pbf(args.pbf, args.out, args.date)
    return 0


if __name__ == "__main__":
    sys.exit(main())
