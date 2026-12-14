#!/usr/bin/env python3
"""
Build China 34-province GTAM v2 offline 3D vector + Chinese label packs for ESP32-P4 (5.08")
plus unified nationwide mapfont.bin (GTF1) and gtam-maps.json manifest.

Supports two modes:
  1) Normal / Shard mode:
       python3 scripts/build_gtam_508.py --china-pbf ... --geojson ... --out dist --provinces <list|all>
       (Use --shard-name <name> to write shard_meta_<name>.json + shard_chars_<name>.json and skip final font/manifest)
  2) Merge mode (after parallel GitHub Actions shard jobs finish):
       python3 scripts/build_gtam_508.py --merge-dir dist_all --out dist_final --date YYYY-MM-DD --release gtam-v2
"""

import argparse
import concurrent.futures
import datetime
import gc
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

from shapely.geometry import mapping, shape

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import build_gtam_core as core  # noqa: E402

PROVINCE_SPECS = [
    ("11", "beijing",      "北京市"),
    ("12", "tianjin",      "天津市"),
    ("13", "hebei",        "河北省"),
    ("14", "shanxi",       "山西省"),
    ("15", "neimenggu",    "内蒙古自治区"),
    ("21", "liaoning",     "辽宁省"),
    ("22", "jilin",        "吉林省"),
    ("23", "heilongjiang", "黑龙江省"),
    ("31", "shanghai",     "上海市"),
    ("32", "jiangsu",      "江苏省"),
    ("33", "zhejiang",     "浙江省"),
    ("34", "anhui",        "安徽省"),
    ("35", "fujian",       "福建省"),
    ("36", "jiangxi",      "江西省"),
    ("37", "shandong",     "山东省"),
    ("41", "henan",        "河南省"),
    ("42", "hubei",        "湖北省"),
    ("43", "hunan",        "湖南省"),
    ("44", "guangdong",    "广东省"),
    ("45", "guangxi",      "广西壮族自治区"),
    ("46", "hainan",       "海南省"),
    ("50", "chongqing",    "重庆市"),
    ("51", "sichuan",      "四川省"),
    ("52", "guizhou",      "贵州省"),
    ("53", "yunnan",       "云南省"),
    ("54", "xizang",       "西藏自治区"),
    ("61", "shaanxi",      "陕西省"),
    ("62", "gansu",        "甘肃省"),
    ("63", "qinghai",      "青海省"),
    ("64", "ningxia",      "宁夏回族自治区"),
    ("65", "xinjiang",     "新疆维吾尔自治区"),
    ("81", "hongkong",     "香港特别行政区"),
    ("82", "macau",        "澳门特别行政区"),
    ("71", "taiwan",       "台湾省"),
]

BORDER_BUFFER_DEG = 0.15  # ~16 km cross-border overlap for seamless province boundary driving


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            b = f.read(1 << 20)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def extract_provinces_pbf(china_pbf: Path, geojson_path: Path, work_dir: Path, selected_ids: set[str]):
    """Split filtered China+Taiwan PBF into per-province .osm.pbf using low-memory C++ osmium extract."""
    with open(geojson_path, "r", encoding="utf-8") as f:
        gj = json.load(f)
    by_code = {}
    for feat in gj.get("features", []):
        cid = str(feat.get("properties", {}).get("id", "")).strip()
        if cid:
            # 0.15 deg (~16 km) overlap + 0.02 deg (~2 km) simplification keeps polygons compact & fast
            by_code[cid] = shape(feat["geometry"]).buffer(BORDER_BUFFER_DEG).simplify(0.02)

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

    # Small batches (4 provinces) keep osmium extract RAM strictly under ~2 GB on GitHub runners
    batch_size = 4
    pbf_dir_abs = str(pbf_dir.resolve())
    china_pbf_abs = str(china_pbf.resolve())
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
            ["osmium", "extract", "--overwrite", "-s", "simple", "-c", str(cfg_path.resolve()), china_pbf_abs],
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
    del ext
    gc.collect()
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


def run_merge(merge_dir: Path, out_dir: Path, rel_date: str, release_tag: str):
    out_dir.mkdir(parents=True, exist_ok=True)
    results = {}
    all_chars = set()

    for meta_file in sorted(merge_dir.rglob("shard_meta_*.json")):
        with open(meta_file, "r", encoding="utf-8") as mf:
            entries = json.load(mf)
        for e in entries:
            results[e["id"]] = e

    for chars_file in sorted(merge_dir.rglob("shard_chars_*.json")):
        with open(chars_file, "r", encoding="utf-8") as cf:
            all_chars.update(json.load(cf))

    for gtam_file in sorted(merge_dir.rglob("*.gtam")):
        dst = out_dir / gtam_file.name
        if gtam_file.resolve() != dst.resolve():
            shutil.copy2(gtam_file, dst)

    ordered = [results[pid] for _c, pid, _n in PROVINCE_SPECS if pid in results]
    if not ordered:
        raise RuntimeError(f"No provincial metadata found under {merge_dir}")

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
        "release": release_tag,
        "date": rel_date,
        "font": font_obj,
        "provinces": ordered,
    }
    manifest_path = out_dir / "gtam-maps.json"
    with open(manifest_path, "w", encoding="utf-8") as mf:
        json.dump(manifest, mf, ensure_ascii=False, indent=2)
    print(
        f"[MERGE OK] {len(ordered)} provinces, unified mapfont.bin glyphs="
        f"{font_obj['glyphs'] if font_obj else 0} ({font_obj['bytes']/1024:.1f} KB)",
        flush=True,
    )


def main():
    ap = argparse.ArgumentParser(description="Build 34 provincial GTAM v2 maps + mapfont.bin + gtam-maps.json")
    ap.add_argument("--china-pbf", default="", help="Merged/filtered China+Taiwan .osm.pbf")
    ap.add_argument("--geojson", default="", help="data/china_provinces.geojson")
    ap.add_argument("--work", default="work_gtam", help="Temp working directory")
    ap.add_argument("--out", required=True, help="Output dist directory")
    ap.add_argument("--provinces", default="all", help="'all' or comma-separated province IDs")
    ap.add_argument("--workers", type=int, default=2, help="Parallel province workers")
    ap.add_argument("--date", default="", help="Release date YYYY-MM-DD")
    ap.add_argument("--release", default="gtam-v2", help="GitHub Release tag")
    ap.add_argument("--shard-name", default="", help="If set, emit shard_meta_<name>.json & shard_chars_<name>.json")
    ap.add_argument("--merge-dir", default="", help="Merge mode: collect shard outputs and build unified mapfont.bin + gtam-maps.json")
    args = ap.parse_args()

    rel_date = args.date or datetime.datetime.utcnow().strftime("%Y-%m-%d")
    out_dir = Path(args.out)

    if args.merge_dir:
        run_merge(Path(args.merge_dir), out_dir, rel_date, args.release)
        return

    if not args.china_pbf or not args.geojson:
        ap.error("--china-pbf and --geojson are required unless --merge-dir is given")

    selected = set()
    if args.provinces.strip().lower() not in ("", "all"):
        selected = {x.strip().lower() for x in args.provinces.split(",") if x.strip()}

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

    ordered = [results[pid] for _c, pid, _n in PROVINCE_SPECS if pid in results]

    if args.shard_name:
        with open(out_dir / f"shard_meta_{args.shard_name}.json", "w", encoding="utf-8") as mf:
            json.dump(ordered, mf, ensure_ascii=False, indent=2)
        with open(out_dir / f"shard_chars_{args.shard_name}.json", "w", encoding="utf-8") as cf:
            json.dump(sorted(all_chars), cf, ensure_ascii=False)
        print(f"[SHARD OK] {args.shard_name}: {len(ordered)} provinces, {len(all_chars)} unique chars", flush=True)
        return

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
