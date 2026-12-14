#!/usr/bin/env python3
"""
build_gtam_508.py — Build 34 China provincial GTAM v2 offline vector + Chinese label maps
plus unified nationwide mapfont.bin (GTF1) and gtam-maps.json manifest for ESP32-P4 5.08" displays.

Each provincial .gtam file is theme-independent vector + label data (water, parks, woods,
outlined buildings, railways, 6-tier roads, and deduplicated Chinese road/place/water/park/
building/subway labels), rendered in real time by ESP32-P4 in either Light AMap or GTA Dark style.
"""

import argparse
import concurrent.futures
import datetime
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

from shapely.geometry import mapping, shape

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import build_gtam_core as core  # noqa: E402

BORDER_BUFFER_DEG = 0.045  # ~5 km overlap so border roads never clip

PROVINCE_SPECS = [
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


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            chunk = f.read(1024 * 1024)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def extract_provinces_pbf(china_pbf: Path, geojson_path: Path, work_dir: Path, selected_ids: set):
    """Split china-all.osm.pbf into per-province .osm.pbf using fast C++ osmium extract."""
    with open(geojson_path, "r", encoding="utf-8") as f:
        gj = json.load(f)
    by_code = {}
    for feat in gj.get("features", []):
        cid = str(feat.get("properties", {}).get("id", "")).strip()
        if cid:
            by_code[cid] = shape(feat["geometry"]).buffer(BORDER_BUFFER_DEG).simplify(0.004)

    poly_dir = work_dir / "polys"
    pbf_dir = work_dir / "pbfs"
    poly_dir.mkdir(parents=True, exist_ok=True)
    pbf_dir.mkdir(parents=True, exist_ok=True)

    targets = []
    for code, pid, name in PROVINCE_SPECS:
        if selected_ids and pid not in selected_ids:
            continue
        geom = by_code.get(code)
        if geom is None:
            print(f"[WARN] Missing polygon for {pid}", flush=True)
            continue
        poly_gj = poly_dir / f"{pid}.geojson"
        with open(poly_gj, "w", encoding="utf-8") as pf:
            json.dump({"type": "Feature", "properties": {}, "geometry": mapping(geom)}, pf)
        out_pbf = pbf_dir / f"{pid}.osm.pbf"
        targets.append((code, pid, name, poly_gj, out_pbf))

    # Run osmium extract in batches of 12 provinces to keep RAM usage well under 3 GB
    batch_size = 12
    pbf_dir_abs = str(pbf_dir.resolve())
    for i in range(0, len(targets), batch_size):
        batch = targets[i : i + batch_size]
        cfg = {
            "directory": pbf_dir_abs,
            "extracts": [
                {
                    "output": f"{pid}.osm.pbf",
                    "polygon": {"file_name": str(poly_gj.resolve()), "file_type": "geojson"},
                }
                for _code, pid, _name, poly_gj, _out_pbf in batch
            ],
        }
        cfg_path = work_dir / f"extract_batch_{i}.json"
        with open(cfg_path, "w", encoding="utf-8") as cf:
            json.dump(cfg, cf)
        t0 = time.time()
        print(f"[EXTRACT] Batch {i // batch_size + 1}: {[b[1] for b in batch]} ...", flush=True)
        subprocess.run(
            ["osmium", "extract", "--overwrite", "-s", "simple", "-c", str(cfg_path.resolve()), str(china_pbf.resolve())],
            check=True,
        )
        print(f"[EXTRACT] Batch done in {time.time() - t0:.1f}s", flush=True)

    return [(code, pid, name, out_pbf) for code, pid, name, _pgj, out_pbf in targets]


def build_one_province(args_tuple):
    code, pid, name, pbf_path, out_dir = args_tuple
    t0 = time.time()
    out_gtam = Path(out_dir) / f"{pid}.gtam"
    ext = core.GtaMapExtractor(bbox=None)
    pbf_abs = os.path.abspath(str(pbf_path))
    ext.apply_file(pbf_abs, locations=True, idx="flex_mem")
    meta, chars = core.write_gtam(ext, str(out_gtam), pid.capitalize(), write_font=False)
    sha = sha256_file(out_gtam)
    try:
        os.remove(pbf_abs)
    except OSError:
        pass
    elapsed = time.time() - t0
    print(
        f"  [DONE] {name:<8s} ({pid:<12s}) | {meta['bytes']/1048576:.2f} MB | "
        f"tiles={meta['tiles']} labels={meta['labels']} | {elapsed:.1f}s",
        flush=True,
    )
    return {
        "id": pid,
        "name": name,
        "file": f"{pid}.gtam",
        "bytes": meta["bytes"],
        "sha256": sha,
        "tiles": meta["tiles"],
        "features": meta["features"],
        "labels": meta["labels"],
        "bbox": meta["bbox"],
    }, list(chars)


def main():
    ap = argparse.ArgumentParser(description="Build 34 provincial GTAM v2 maps + mapfont.bin + gtam-maps.json")
    ap.add_argument("--china-pbf", required=True, help="Merged China+Taiwan .osm.pbf")
    ap.add_argument("--geojson", required=True, help="data/china_provinces.geojson")
    ap.add_argument("--work", default="work_gtam", help="Temp working directory")
    ap.add_argument("--out", required=True, help="Output dist directory")
    ap.add_argument("--provinces", default="all", help="'all' or comma-separated province IDs (e.g. guangdong,zhejiang)")
    ap.add_argument("--workers", type=int, default=4, help="Parallel province workers")
    ap.add_argument("--date", default="", help="Release date YYYY-MM-DD")
    ap.add_argument("--release", default="gtam-v2", help="GitHub Release tag")
    args = ap.parse_args()

    rel_date = args.date or datetime.datetime.utcnow().strftime("%Y-%m-%d")
    selected = set()
    if args.provinces.strip().lower() not in ("", "all"):
        selected = {x.strip().lower() for x in args.provinces.split(",") if x.strip()}

    out_dir = Path(args.out)
    work_dir = Path(args.work)
    out_dir.mkdir(parents=True, exist_ok=True)
    work_dir.mkdir(parents=True, exist_ok=True)

    targets = extract_provinces_pbf(Path(args.china_pbf), Path(args.geojson), work_dir, selected)
    jobs = [(code, pid, name, pbf, str(out_dir)) for code, pid, name, pbf in targets]

    all_chars = set()
    results = {}
    print(f"[BUILD] Compiling {len(jobs)} province(s) across {args.workers} workers ...", flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=max(1, args.workers)) as ex:
        futs = {ex.submit(build_one_province, j): j[1] for j in jobs}
        for fut in concurrent.futures.as_completed(futs):
            pid = futs[fut]
            entry, chars = fut.result()
            results[pid] = entry
            all_chars.update(chars)

    # Preserve standard GB/T 2260 province ordering
    ordered = [results[pid] for _c, pid, _n in PROVINCE_SPECS if pid in results]

    font_path = out_dir / "mapfont.bin"
    font_meta = core.write_mapfont_gtf(all_chars, str(font_path), px_size=20)
    font_obj = None
    if font_meta and font_path.is_file():
        font_obj = {
            "file": "mapfont.bin",
            "bytes": font_meta["bytes"],
            "sha256": sha256_file(font_path),
            "glyphs": font_meta["glyphs"],
            "pxSize": font_meta["pxSize"],
        }

    manifest = {
        "format": "GTAM2",
        "release": args.release,
        "date": rel_date,
        "font": font_obj,
        "provinces": ordered,
    }
    manifest_path = out_dir / "gtam-maps.json"
    with open(manifest_path, "w", encoding="utf-8") as mf:
        json.dump(manifest, mf, ensure_ascii=False, indent=2)
    print(f"[OK] Wrote {manifest_path} ({len(ordered)} provinces, font glyphs={font_obj['glyphs'] if font_obj else 0})", flush=True)


if __name__ == "__main__":
    main()
