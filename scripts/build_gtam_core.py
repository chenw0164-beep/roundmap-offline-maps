#!/usr/bin/env python3
"""
build_gtam.py — PC-side One-Click Offline GTA V Vector Map Builder (.gtam v1)
for ESP32-P4 5.08" 720x720 Navigation Screen (MicroSD /maps/*.gtam).

Usage examples:
  # Build Guangdong province (auto-downloads from Geofabrik if needed)
  python build_gtam.py --region guangdong --out out/guangdong.gtam

  # Build from an existing local .osm.pbf and verify Dongguan + Guangzhou PNGs
  python build_gtam.py --pbf cache/guangdong-latest.osm.pbf --out out/guangdong.gtam --name Guangdong --verify

  # Build any custom city bbox from a province PBF
  python build_gtam.py --pbf cache/guangdong-latest.osm.pbf --bbox 113.15,22.45,114.45,23.45 --out out/prd.gtam --name PRD

GTAM v1 Binary Format (little-endian):
  Header (64 bytes):
    0..3   magic = "GTAM"
    4..5   uint16 version = 1
    6..7   uint16 zoom = 14
    8..11  uint32 tileCount
    12..15 uint32 indexOffset (= 64)
    16..19 uint32 dataOffset
    20..23 int32  minLatE7
    24..27 int32  maxLatE7
    28..31 int32  minLonE7
    32..35 int32  maxLonE7
    36..39 uint32 flags (0 = raw uncompressed tile payloads)
    40..43 uint32 totalFeatures
    44..59 char[16] regionName (UTF-8, NUL-padded)
    60..63 uint32 reserved (= 0)

  Tile Index (tileCount * 16 bytes, sorted ascending by ((tx << 16) | ty)):
    0..1   uint16 tx
    2..3   uint16 ty
    4..7   uint32 offset (absolute file byte offset)
    8..11  uint32 size   (tile payload byte length)
    12..15 uint32 meta   (low16 = polyCount + lineCount, high16 = flags)

  Tile Payload (local tile coords 0..4095, signed int16 with [-64..4160] margin):
    TileHeader (16 bytes):
      uint16 polyCount
      uint16 lineCount
      uint32 polyBytes
      uint32 lineBytes
      uint32 reserved
    Polygons (sorted by layer 0..3):
      uint8  layer (0=WOOD/GRASS, 1=PARK, 2=WATER, 3=BUILDING)
      uint8  flags (bit0 = draw outline)
      uint16 ptCount (3..512)
      int16  xy[ptCount * 2]
    Polylines (sorted by layer 0..7):
      uint8  layer (0=WATERWAY, 1=RAIL, 2=MINOR, 3=TERTIARY, 4=SECONDARY, 5=PRIMARY, 6=MOTORWAY, 7=BRIDGE)
      uint8  flags (bit0 = bridge, bit1 = tunnel)
      uint16 ptCount (2..512)
      int16  xy[ptCount * 2]
"""

import argparse
import collections
import math
import os
import re
import struct
import sys
import time
import urllib.request

import osmium
import osmium.geom
from shapely import wkb as shp_wkb
from shapely.geometry import Polygon, MultiPolygon, LineString, MultiLineString, box
from shapely.ops import clip_by_rect

ZOOM = 14
N_TILES = 1 << ZOOM
TILE_EXTENT = 4096
TILE_MARGIN = 64  # seamless overlap margin in tile-local units (~35m)

# Polygon layer IDs (strict painter's draw order)
POLY_WOOD = 0
POLY_PARK = 1
POLY_WATER = 2
POLY_BUILDING = 3

# Polyline layer IDs (strict painter's draw order)
LINE_WATERWAY = 0
LINE_RAIL = 1
LINE_MINOR = 2
LINE_TERTIARY = 3
LINE_SECONDARY = 4
LINE_PRIMARY = 5
LINE_MOTORWAY = 6
LINE_BRIDGE = 7

# Label kind IDs (GTAM v2)
LBL_PLACE = 0
LBL_WATER = 1
LBL_PARK = 2
LBL_ROAD_MAJOR = 3
LBL_ROAD_MINOR = 4
LBL_BUILDING = 5
LBL_POI = 6

# Per-tile hard budgets so ESP32-P4 PSRAM rasterizer stays blazingly fast (<100ms per 1024x1024 basemap)
MAX_POLYS_PER_TILE = 650
MAX_BLDGS_PER_TILE = 460
MAX_LINES_PER_TILE = 480
MAX_LABELS_PER_TILE = 48
MAX_PTS_PER_FEATURE = 360

_RE_CJK = re.compile(r"[\u4e00-\u9fff]")
_RE_PAREN_NOISE = re.compile(r"[\(（][^\)）]{1,12}[\)）]")
_RE_TAIL_LATIN = re.compile(r"[\s/\-]+[A-Za-z][A-Za-z0-9\s\.\-&',/]*$")


def clean_label_name(tags, allow_ref: bool = False) -> str:
    raw = tags.get("name:zh") or tags.get("name:zh-Hans") or tags.get("name") or ""
    if not raw and allow_ref:
        raw = tags.get("ref") or ""
    if not raw:
        return ""
    s = raw.strip()
    if "/" in s:
        parts = [p.strip() for p in s.split("/") if p.strip()]
        cjk_parts = [p for p in parts if _RE_CJK.search(p)]
        s = cjk_parts[0] if cjk_parts else parts[0]
    if ";" in s:
        s = s.split(";", 1)[0].strip()
    if "；" in s:
        s = s.split("；", 1)[0].strip()
    if _RE_CJK.search(s):
        s = _RE_TAIL_LATIN.sub("", s).strip()
        s = _RE_PAREN_NOISE.sub("", s).strip()
    # Keep clean concise map label (<= 11 chars / <= 36 UTF-8 bytes)
    if not s or len(s) > 13:
        return ""
    if len(s.encode("utf-8")) > 36:
        return ""
    # Skip pure punctuation or single ASCII char
    if len(s) == 1 and ord(s) < 128:
        return ""
    return s


PLACE_PRIO = {
    "city": 250,
    "town": 235,
    "suburb": 230,
    "district": 230,
    "quarter": 212,
    "neighbourhood": 196,
    "village": 182,
    "hamlet": 168,
}

AMENITY_PRIO = {
    "hospital": 196,
    "university": 190,
    "college": 182,
    "townhall": 184,
    "library": 176,
    "theatre": 172,
    "cinema": 158,
    "school": 156,
    "police": 152,
    "bus_station": 186,
    "marketplace": 166,
    "community_centre": 154,
}

SHOP_PRIO = {
    "mall": 192,
    "department_store": 184,
    "supermarket": 152,
}

TOURISM_PRIO = {
    "attraction": 194,
    "museum": 188,
    "theme_park": 192,
    "zoo": 188,
    "viewpoint": 174,
    "hotel": 150,
}

GEOFABRIK_CHINA_REGIONS = {
    "guangdong": "https://download.geofabrik.de/asia/china/guangdong-latest.osm.pbf",
    "hainan":    "https://download.geofabrik.de/asia/china/hainan-latest.osm.pbf",
    "fujian":    "https://download.geofabrik.de/asia/china/fujian-latest.osm.pbf",
    "zhejiang":  "https://download.geofabrik.de/asia/china/zhejiang-latest.osm.pbf",
    "jiangsu":   "https://download.geofabrik.de/asia/china/jiangsu-latest.osm.pbf",
    "shanghai":  "https://download.geofabrik.de/asia/china/shanghai-latest.osm.pbf",
    "beijing":   "https://download.geofabrik.de/asia/china/beijing-latest.osm.pbf",
    "sichuan":   "https://download.geofabrik.de/asia/china/sichuan-latest.osm.pbf",
    "guangxi":   "https://download.geofabrik.de/asia/china/guangxi-latest.osm.pbf",
    "hunan":     "https://download.geofabrik.de/asia/china/hunan-latest.osm.pbf",
    "hubei":     "https://download.geofabrik.de/asia/china/hubei-latest.osm.pbf",
    "hongkong":  "https://download.geofabrik.de/asia/china/hong-kong-latest.osm.pbf",
    "china":     "https://download.geofabrik.de/asia/china-latest.osm.pbf",
}

PARK_LEISURE = {"park", "garden", "nature_reserve", "pitch", "golf_course", "recreation_ground", "playground"}
WOOD_NATURAL = {"wood", "scrub", "grassland", "wetland", "heath"}
WOOD_LANDUSE = {"forest", "grass", "meadow", "recreation_ground", "village_green", "cemetery", "orchard", "park"}
WATER_NATURAL = {"water", "bay", "strait", "coastline"}
WATER_LANDUSE = {"reservoir", "basin"}
WATERWAY_AREA = {"riverbank", "dock", "boatyard"}
WATERWAY_LINES = {"river", "canal", "stream"}
RAIL_CLASSES = {"rail", "subway", "light_rail", "tram", "monorail"}

HIGHWAY_MAP = {
    "motorway": LINE_MOTORWAY,
    "motorway_link": LINE_MOTORWAY,
    "trunk": LINE_MOTORWAY,
    "trunk_link": LINE_MOTORWAY,
    "primary": LINE_PRIMARY,
    "primary_link": LINE_PRIMARY,
    "secondary": LINE_SECONDARY,
    "secondary_link": LINE_SECONDARY,
    "tertiary": LINE_TERTIARY,
    "tertiary_link": LINE_TERTIARY,
    "residential": LINE_MINOR,
    "unclassified": LINE_MINOR,
    "living_street": LINE_MINOR,
    "road": LINE_MINOR,
    "service": LINE_MINOR,
}
SKIP_SERVICE = {"parking_aisle", "driveway", "drive-through", "alley", "emergency_access"}


def lonlat_to_tile_f(lon: float, lat: float):
    lat = max(-85.05112878, min(85.05112878, lat))
    gx = (lon + 180.0) / 360.0 * N_TILES
    rad = math.radians(lat)
    gy = (1.0 - math.log(math.tan(rad) + 1.0 / math.cos(rad)) / math.pi) * 0.5 * N_TILES
    return gx, gy


def tile_f_to_lonlat(gx: float, gy: float):
    lon = gx / N_TILES * 360.0 - 180.0
    n = math.pi - 2.0 * math.pi * gy / N_TILES
    lat = math.degrees(math.atan(math.sinh(n)))
    return lon, lat


def simplify_rdp(pts, eps_sq: float):
    """Fast iterative Ramer-Douglas-Peucker simplification on list of (x, y) ints/floats."""
    n = len(pts)
    if n <= 2 or eps_sq <= 0.0:
        return pts
    keep = bytearray(n)
    keep[0] = 1
    keep[n - 1] = 1
    stack = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        ax, ay = pts[a]
        bx, by = pts[b]
        dx = bx - ax
        dy = by - ay
        len2 = dx * dx + dy * dy
        max_d2 = -1.0
        max_i = -1
        for i in range(a + 1, b):
            px, py = pts[i]
            if len2 <= 1e-9:
                d2 = (px - ax) * (px - ax) + (py - ay) * (py - ay)
            else:
                t = ((px - ax) * dx + (py - ay) * dy) / len2
                if t < 0.0:
                    t = 0.0
                elif t > 1.0:
                    t = 1.0
                qx = ax + t * dx
                qy = ay + t * dy
                d2 = (px - qx) * (px - qx) + (py - qy) * (py - qy)
            if d2 > max_d2:
                max_d2 = d2
                max_i = i
        if max_d2 > eps_sq and max_i > a:
            keep[max_i] = 1
            stack.append((a, max_i))
            stack.append((max_i, b))
    return [pts[i] for i in range(n) if keep[i]]


def poly_area2(pts) -> float:
    """2x unsigned shoelace area."""
    n = len(pts)
    if n < 3:
        return 0.0
    s = 0.0
    x0, y0 = pts[-1]
    for x1, y1 in pts:
        s += x0 * y1 - x1 * y0
        x0, y0 = x1, y1
    return abs(s)


def quantize_ring(coords_xy, tx: int, ty: int, simplify_eps: float, min_area_sq: float):
    pts = []
    px_prev = None
    py_prev = None
    for gx, gy in coords_xy:
        lx = int(round((gx - tx) * TILE_EXTENT))
        ly = int(round((gy - ty) * TILE_EXTENT))
        if lx < -TILE_MARGIN:
            lx = -TILE_MARGIN
        elif lx > TILE_EXTENT + TILE_MARGIN:
            lx = TILE_EXTENT + TILE_MARGIN
        if ly < -TILE_MARGIN:
            ly = -TILE_MARGIN
        elif ly > TILE_EXTENT + TILE_MARGIN:
            ly = TILE_EXTENT + TILE_MARGIN
        if lx != px_prev or ly != py_prev:
            pts.append((lx, ly))
            px_prev, py_prev = lx, ly
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts.pop()
    if len(pts) < 3:
        return None, 0.0
    if simplify_eps > 0.0 and len(pts) > 5:
        closed = pts + [pts[0]]
        closed = simplify_rdp(closed, simplify_eps * simplify_eps)
        if len(closed) >= 2 and closed[0] == closed[-1]:
            closed.pop()
        pts = closed
    if len(pts) < 3:
        return None, 0.0
    area = poly_area2(pts) * 0.5
    if area < min_area_sq:
        return None, 0.0
    if len(pts) > MAX_PTS_PER_FEATURE:
        step = len(pts) / float(MAX_PTS_PER_FEATURE)
        pts = [pts[int(i * step)] for i in range(MAX_PTS_PER_FEATURE)]
    return pts, area


def quantize_line(coords_xy, tx: int, ty: int, simplify_eps: float):
    pts = []
    px_prev = None
    py_prev = None
    for gx, gy in coords_xy:
        lx = int(round((gx - tx) * TILE_EXTENT))
        ly = int(round((gy - ty) * TILE_EXTENT))
        if lx < -TILE_MARGIN:
            lx = -TILE_MARGIN
        elif lx > TILE_EXTENT + TILE_MARGIN:
            lx = TILE_EXTENT + TILE_MARGIN
        if ly < -TILE_MARGIN:
            ly = -TILE_MARGIN
        elif ly > TILE_EXTENT + TILE_MARGIN:
            ly = TILE_EXTENT + TILE_MARGIN
        if lx != px_prev or ly != py_prev:
            pts.append((lx, ly))
            px_prev, py_prev = lx, ly
    if len(pts) < 2:
        return None
    if simplify_eps > 0.0 and len(pts) > 3:
        pts = simplify_rdp(pts, simplify_eps * simplify_eps)
    if len(pts) < 2:
        return None
    if len(pts) > MAX_PTS_PER_FEATURE:
        step = len(pts) / float(MAX_PTS_PER_FEATURE)
        pts = [pts[int(i * step)] for i in range(MAX_PTS_PER_FEATURE - 1)] + [pts[-1]]
    return pts


def clip_segment_box(x1, y1, x2, y2, xmin, ymin, xmax, ymax):
    """Liang-Barsky clip to [xmin, xmax] x [ymin, ymax]."""
    dx = x2 - x1
    dy = y2 - y1
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x1 - xmin), (dx, xmax - x1), (-dy, y1 - ymin), (dy, ymax - y1)):
        if p == 0.0:
            if q < 0.0:
                return None
        else:
            r = q / p
            if p < 0.0:
                if r > t1:
                    return None
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return None
                if r < t1:
                    t1 = r
    return (x1 + t0 * dx, y1 + t0 * dy, x1 + t1 * dx, y1 + t1 * dy)


def clip_polyline_to_tile(gpts, tx: int, ty: int, margin_f: float):
    """Fast pure-Python polyline clip into tile [tx - m, tx + 1 + m] x [ty - m, ty + 1 + m]."""
    xmin, xmax = tx - margin_f, tx + 1.0 + margin_f
    ymin, ymax = ty - margin_f, ty + 1.0 + margin_f
    chains = []
    cur = []
    for i in range(len(gpts) - 1):
        x1, y1 = gpts[i]
        x2, y2 = gpts[i + 1]
        if (x1 < xmin and x2 < xmin) or (x1 > xmax and x2 > xmax) or \
           (y1 < ymin and y2 < ymin) or (y1 > ymax and y2 > ymax):
            if len(cur) >= 2:
                chains.append(cur)
            cur = []
            continue
        seg = clip_segment_box(x1, y1, x2, y2, xmin, ymin, xmax, ymax)
        if seg is None:
            if len(cur) >= 2:
                chains.append(cur)
            cur = []
            continue
        cx1, cy1, cx2, cy2 = seg
        if not cur:
            cur = [(cx1, cy1), (cx2, cy2)]
        else:
            lx, ly = cur[-1]
            if abs(lx - cx1) < 1e-6 and abs(ly - cy1) < 1e-6:
                cur.append((cx2, cy2))
            else:
                if len(cur) >= 2:
                    chains.append(cur)
                cur = [(cx1, cy1), (cx2, cy2)]
    if len(cur) >= 2:
        chains.append(cur)
    return chains


class GtaMapExtractor(osmium.SimpleHandler):
    def __init__(self, bbox=None):
        super().__init__()
        self.bbox = bbox  # optional (minLon, minLat, maxLon, maxLat)
        self.wkbfab = osmium.geom.WKBFactory()
        # tile_key ((tx<<16)|ty) -> list of (layer, flags, area_or_prio, pts)
        self.tile_polys = collections.defaultdict(list)
        self.tile_lines = collections.defaultdict(list)
        # tile_key -> list of (kind, priority, lx, ly, score, text)
        self.tile_labels = collections.defaultdict(list)
        self.stats = collections.Counter()
        self.min_lon = 180.0
        self.max_lon = -180.0
        self.min_lat = 90.0
        self.max_lat = -90.0
        self.t0 = time.time()
        self.last_log = self.t0

    def _maybe_log(self):
        now = time.time()
        if now - self.last_log >= 5.0:
            self.last_log = now
            print(
                f"  [PARSE {now - self.t0:5.1f}s] tiles={len(self.tile_polys) | len(self.tile_lines)} "
                f"roads={self.stats['roads']} bldgs={self.stats['buildings']} "
                f"water={self.stats['water']} parks={self.stats['parks']} rail={self.stats['rail']}",
                flush=True,
            )

    def _in_bbox(self, minx, miny, maxx, maxy):
        if self.bbox is None:
            return True
        b0, b1, b2, b3 = self.bbox
        return not (maxx < b0 or minx > b2 or maxy < b1 or miny > b3)

    def _update_bounds(self, lon, lat):
        if lon < self.min_lon: self.min_lon = lon
        if lon > self.max_lon: self.max_lon = lon
        if lat < self.min_lat: self.min_lat = lat
        if lat > self.max_lat: self.max_lat = lat

    def _add_label_ll(self, lon: float, lat: float, kind: int, prio: int, text: str, score: float = 1.0):
        if not text:
            return
        if not self._in_bbox(lon, lat, lon, lat):
            return
        gx, gy = lonlat_to_tile_f(lon, lat)
        tx = int(math.floor(gx))
        ty = int(math.floor(gy))
        if tx < 0 or ty < 0 or tx >= N_TILES or ty >= N_TILES:
            return
        lx = max(0, min(TILE_EXTENT - 1, int(round((gx - tx) * TILE_EXTENT))))
        ly = max(0, min(TILE_EXTENT - 1, int(round((gy - ty) * TILE_EXTENT))))
        self.tile_labels[(tx << 16) | ty].append((kind, prio, lx, ly, score, text))
        self.stats["labels"] += 1

    def _add_label_tile(self, tx: int, ty: int, lx: int, ly: int, kind: int, prio: int, text: str, score: float = 1.0):
        if not text:
            return
        lx = max(0, min(TILE_EXTENT - 1, lx))
        ly = max(0, min(TILE_EXTENT - 1, ly))
        self.tile_labels[(tx << 16) | ty].append((kind, prio, lx, ly, score, text))
        self.stats["labels"] += 1

    def node(self, n):
        if not n.tags or not n.location.valid():
            return
        tags = n.tags
        lon = n.location.lon
        lat = n.location.lat
        if not self._in_bbox(lon, lat, lon, lat):
            return

        place = tags.get("place")
        if place in PLACE_PRIO:
            nm = clean_label_name(tags)
            if nm:
                self._add_label_ll(lon, lat, LBL_PLACE, PLACE_PRIO[place], nm, float(PLACE_PRIO[place]))
            return

        rw = tags.get("railway")
        if rw in ("station", "halt") or tags.get("station") == "subway":
            nm = clean_label_name(tags)
            if nm:
                if _RE_CJK.search(nm) and not nm.endswith("站"):
                    nm = nm + "站"
                if len(nm.encode("utf-8")) <= 36:
                    self._add_label_ll(lon, lat, LBL_POI, 206, nm, 206.0)
            return

        am = tags.get("amenity")
        if am in AMENITY_PRIO:
            nm = clean_label_name(tags)
            if nm:
                self._add_label_ll(lon, lat, LBL_BUILDING, AMENITY_PRIO[am], nm, float(AMENITY_PRIO[am]))
            return

        sh = tags.get("shop")
        if sh in SHOP_PRIO:
            nm = clean_label_name(tags)
            if nm:
                self._add_label_ll(lon, lat, LBL_BUILDING, SHOP_PRIO[sh], nm, float(SHOP_PRIO[sh]))
            return

        tr = tags.get("tourism")
        if tr in TOURISM_PRIO:
            nm = clean_label_name(tags)
            if nm:
                self._add_label_ll(lon, lat, LBL_BUILDING, TOURISM_PRIO[tr], nm, float(TOURISM_PRIO[tr]))
            return

        if tags.get("building") and tags.get("building") != "no":
            nm = clean_label_name(tags)
            if nm:
                self._add_label_ll(lon, lat, LBL_BUILDING, 148, nm, 148.0)

    def _emit_polygon(self, exterior_ll, layer: int, flags: int):
        if len(exterior_ll) < 4:
            return
        gpts = []
        min_gx = 1e18
        max_gx = -1e18
        min_gy = 1e18
        max_gy = -1e18
        for lon, lat in exterior_ll:
            gx, gy = lonlat_to_tile_f(lon, lat)
            gpts.append((gx, gy))
            if gx < min_gx: min_gx = gx
            if gx > max_gx: max_gx = gx
            if gy < min_gy: min_gy = gy
            if gy > max_gy: max_gy = gy

        tx0 = max(0, int(math.floor(min_gx)))
        tx1 = min(N_TILES - 1, int(math.floor(max_gx)))
        ty0 = max(0, int(math.floor(min_gy)))
        ty1 = min(N_TILES - 1, int(math.floor(max_gy)))

        # Avoid exploding on gigantic malformed coastlines (> 60x60 tiles = 130x130 km single outer ring)
        if (tx1 - tx0 + 1) * (ty1 - ty0 + 1) > 1600:
            return

        if layer == POLY_BUILDING:
            simp_eps = 2.6   # ~1.4m simplification for crisp GTA buildings
            min_area = 55.0  # ~16 m^2 minimum building footprint
        elif layer == POLY_WATER:
            simp_eps = 3.5
            min_area = 120.0
        else:
            simp_eps = 4.5
            min_area = 260.0

        # Fast path: single-tile polygon (99% of buildings & small parks!)
        if tx0 == tx1 and ty0 == ty1:
            pts, area = quantize_ring(gpts, tx0, ty0, simp_eps, min_area)
            if pts is not None:
                key = (tx0 << 16) | ty0
                self.tile_polys[key].append((layer, flags, area, pts))
            return

        # Multi-tile polygon: clip cleanly per tile in Web Mercator space using Shapely
        try:
            poly = Polygon(gpts)
            if not poly.is_valid:
                poly = poly.buffer(0)
            if poly.is_empty:
                return
        except Exception:
            return

        margin_f = TILE_MARGIN / float(TILE_EXTENT)
        for tx in range(tx0, tx1 + 1):
            for ty in range(ty0, ty1 + 1):
                try:
                    clipped = clip_by_rect(
                        poly,
                        tx - margin_f,
                        ty - margin_f,
                        tx + 1.0 + margin_f,
                        ty + 1.0 + margin_f,
                    )
                except Exception:
                    continue
                if clipped.is_empty:
                    continue
                geoms = clipped.geoms if isinstance(clipped, MultiPolygon) else (
                    [clipped] if isinstance(clipped, Polygon) else []
                )
                key = (tx << 16) | ty
                for g in geoms:
                    if g.is_empty:
                        continue
                    pts, area = quantize_ring(list(g.exterior.coords), tx, ty, simp_eps, min_area)
                    if pts is not None:
                        self.tile_polys[key].append((layer, flags, area, pts))

    def area(self, a):
        tags = a.tags
        bldg = tags.get("building")
        nat = tags.get("natural")
        lu = tags.get("landuse")
        leis = tags.get("leisure")
        ww = tags.get("waterway")
        wt = tags.get("water")

        layer = -1
        flags = 0
        stat_key = None

        if bldg and bldg != "no":
            layer = POLY_BUILDING
            flags = 1  # crisp architectural outline
            stat_key = "buildings"
        elif nat in WATER_NATURAL or lu in WATER_LANDUSE or ww in WATERWAY_AREA or wt:
            layer = POLY_WATER
            flags = 1  # dark shoreline outline
            stat_key = "water"
        elif leis in PARK_LEISURE:
            layer = POLY_PARK
            flags = 1
            stat_key = "parks"
        elif nat in WOOD_NATURAL or lu in WOOD_LANDUSE:
            layer = POLY_WOOD
            flags = 0
            stat_key = "parks"
        else:
            return

        try:
            wkb = self.wkbfab.create_multipolygon(a)
            geom = shp_wkb.loads(wkb, hex=True)
        except Exception:
            return

        if geom.is_empty:
            return
        minx, miny, maxx, maxy = geom.bounds
        if not self._in_bbox(minx, miny, maxx, maxy):
            return

        self._update_bounds(minx, miny)
        self._update_bounds(maxx, maxy)
        self.stats[stat_key] += 1

        polys = geom.geoms if isinstance(geom, MultiPolygon) else (
            [geom] if isinstance(geom, Polygon) else []
        )
        area_name = clean_label_name(tags)
        largest_p = None
        largest_a = 0.0
        for p in polys:
            if p.is_empty:
                continue
            self._emit_polygon(list(p.exterior.coords), layer, flags)
            if area_name:
                pa = p.area
                if pa > largest_a:
                    largest_a = pa
                    largest_p = p

        if area_name and largest_p is not None:
            try:
                rp = largest_p.representative_point()
                # Area boost so major rivers, parks, plazas, and landmark towers outrank small sheds
                area_m2 = largest_a * (111320.0 * 102000.0)
                if layer == POLY_WATER:
                    if area_m2 >= 6000.0:
                        pr = 222 if area_m2 >= 60000.0 else 198
                        self._add_label_ll(rp.x, rp.y, LBL_WATER, pr, area_name, area_m2)
                elif layer in (POLY_PARK, POLY_WOOD):
                    if area_m2 >= 1800.0:
                        pr = 204 if area_m2 >= 30000.0 else 186
                        self._add_label_ll(rp.x, rp.y, LBL_PARK, pr, area_name, area_m2)
                elif layer == POLY_BUILDING:
                    am = tags.get("amenity")
                    sh = tags.get("shop")
                    tr = tags.get("tourism")
                    base_pr = 148
                    if am in AMENITY_PRIO:
                        base_pr = max(base_pr, AMENITY_PRIO[am])
                    if sh in SHOP_PRIO:
                        base_pr = max(base_pr, SHOP_PRIO[sh])
                    if tr in TOURISM_PRIO:
                        base_pr = max(base_pr, TOURISM_PRIO[tr])
                    if area_m2 >= 4500.0:
                        base_pr = min(195, base_pr + 18)
                    elif area_m2 >= 1200.0:
                        base_pr = min(185, base_pr + 10)
                    self._add_label_ll(rp.x, rp.y, LBL_BUILDING, base_pr, area_name, area_m2)
            except Exception:
                pass
        self._maybe_log()

    def way(self, w):
        if len(w.nodes) < 2:
            return
        tags = w.tags
        hw = tags.get("highway")
        rw = tags.get("railway")
        ww = tags.get("waterway")

        layer = -1
        flags = 0
        stat_key = None

        if hw in HIGHWAY_MAP:
            if hw == "service" and tags.get("service") in SKIP_SERVICE:
                return
            layer = HIGHWAY_MAP[hw]
            if tags.get("bridge") in ("yes", "viaduct", "1", "true"):
                flags |= 1
                if layer >= LINE_SECONDARY:
                    layer = LINE_BRIDGE
            if tags.get("tunnel") in ("yes", "1", "true"):
                flags |= 2
            stat_key = "roads"
        elif rw in RAIL_CLASSES:
            if tags.get("tunnel") in ("yes", "1", "true"):
                return
            layer = LINE_RAIL
            stat_key = "rail"
        elif ww in WATERWAY_LINES:
            layer = LINE_WATERWAY
            stat_key = "water"
        else:
            return

        gpts = []
        min_lon = 180.0
        max_lon = -180.0
        min_lat = 90.0
        max_lat = -90.0
        min_gx = 1e18
        max_gx = -1e18
        min_gy = 1e18
        max_gy = -1e18

        for nd in w.nodes:
            if not nd.location.valid():
                continue
            lon = nd.location.lon
            lat = nd.location.lat
            if lon < min_lon: min_lon = lon
            if lon > max_lon: max_lon = lon
            if lat < min_lat: min_lat = lat
            if lat > max_lat: max_lat = lat
            gx, gy = lonlat_to_tile_f(lon, lat)
            gpts.append((gx, gy))
            if gx < min_gx: min_gx = gx
            if gx > max_gx: max_gx = gx
            if gy < min_gy: min_gy = gy
            if gy > max_gy: max_gy = gy

        if len(gpts) < 2:
            return
        if not self._in_bbox(min_lon, min_lat, max_lon, max_lat):
            return

        self._update_bounds(min_lon, min_lat)
        self._update_bounds(max_lon, max_lat)
        self.stats[stat_key] += 1

        tx0 = max(0, int(math.floor(min_gx)))
        tx1 = min(N_TILES - 1, int(math.floor(max_gx)))
        ty0 = max(0, int(math.floor(min_gy)))
        ty1 = min(N_TILES - 1, int(math.floor(max_gy)))

        simp_eps = 2.0 if layer >= LINE_SECONDARY else 3.0

        # Extract road / river label metadata
        line_name = ""
        line_lbl_kind = -1
        line_lbl_prio = 0
        if stat_key == "roads":
            line_name = clean_label_name(tags, allow_ref=(layer == LINE_MOTORWAY))
            if line_name:
                if layer >= LINE_MOTORWAY:
                    line_lbl_kind, line_lbl_prio = LBL_ROAD_MAJOR, 214
                elif layer == LINE_PRIMARY:
                    line_lbl_kind, line_lbl_prio = LBL_ROAD_MAJOR, 200
                elif layer == LINE_SECONDARY:
                    line_lbl_kind, line_lbl_prio = LBL_ROAD_MAJOR, 186
                elif layer == LINE_TERTIARY:
                    line_lbl_kind, line_lbl_prio = LBL_ROAD_MAJOR, 172
                else:
                    line_lbl_kind, line_lbl_prio = LBL_ROAD_MINOR, 138
        elif stat_key == "water" and ww in ("river", "canal"):
            line_name = clean_label_name(tags)
            if line_name:
                line_lbl_kind, line_lbl_prio = LBL_WATER, 216

        def _emit_line_label(tx_i, ty_i, pts_q):
            if line_lbl_kind < 0 or not pts_q or len(pts_q) < 2:
                return
            # Compute polyline length in tile units & pick visual midpoint
            total_l = 0.0
            seg_ls = []
            for idx_p in range(len(pts_q) - 1):
                dx_p = pts_q[idx_p + 1][0] - pts_q[idx_p][0]
                dy_p = pts_q[idx_p + 1][1] - pts_q[idx_p][1]
                sl = math.hypot(dx_p, dy_p)
                seg_ls.append(sl)
                total_l += sl
            if total_l < 110.0:
                return
            half_l = total_l * 0.5
            acc = 0.0
            mx, my = pts_q[len(pts_q) // 2]
            for idx_p, sl in enumerate(seg_ls):
                if acc + sl >= half_l and sl > 1e-3:
                    frac = (half_l - acc) / sl
                    mx = int(round(pts_q[idx_p][0] + frac * (pts_q[idx_p + 1][0] - pts_q[idx_p][0])))
                    my = int(round(pts_q[idx_p][1] + frac * (pts_q[idx_p + 1][1] - pts_q[idx_p][1])))
                    break
                acc += sl
            if 24 <= mx <= TILE_EXTENT - 24 and 24 <= my <= TILE_EXTENT - 24:
                self._add_label_tile(tx_i, ty_i, mx, my, line_lbl_kind, line_lbl_prio, line_name, total_l)

        # Fast path: single-tile polyline
        if tx0 == tx1 and ty0 == ty1:
            pts = quantize_line(gpts, tx0, ty0, simp_eps)
            if pts is not None:
                self.tile_lines[(tx0 << 16) | ty0].append((layer, flags, pts))
                _emit_line_label(tx0, ty0, pts)
            self._maybe_log()
            return

        margin_f = TILE_MARGIN / float(TILE_EXTENT)
        for tx in range(tx0, tx1 + 1):
            for ty in range(ty0, ty1 + 1):
                chains = clip_polyline_to_tile(gpts, tx, ty, margin_f)
                key = (tx << 16) | ty
                best_pts = None
                best_len = 0.0
                for ch in chains:
                    pts = quantize_line(ch, tx, ty, simp_eps)
                    if pts is not None:
                        self.tile_lines[key].append((layer, flags, pts))
                        if line_lbl_kind >= 0 and len(pts) >= 2:
                            clen = sum(
                                math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                                for i in range(len(pts) - 1)
                            )
                            if clen > best_len:
                                best_len = clen
                                best_pts = pts
                if best_pts is not None:
                    _emit_line_label(tx, ty, best_pts)
        self._maybe_log()


def download_region(region: str, cache_dir: str) -> str:
    url = GEOFABRIK_CHINA_REGIONS.get(region.lower())
    if not url:
        raise ValueError(f"Unknown region '{region}'. Supported: {', '.join(sorted(GEOFABRIK_CHINA_REGIONS))}")
    os.makedirs(cache_dir, exist_ok=True)
    out_path = os.path.join(cache_dir, f"{region.lower()}-latest.osm.pbf")
    if os.path.exists(out_path) and os.path.getsize(out_path) > 100_000:
        print(f"[CACHE] Using existing PBF: {out_path} ({os.path.getsize(out_path)/1048576:.1f} MB)")
        return out_path
    try:
        from fast_fetch import download_multi
        download_multi(url, out_path, workers=12)
        return out_path
    except Exception as e:
        print(f"[DOWNLOAD] Multi-thread fallback ({e}), using single stream...", flush=True)
    print(f"[DOWNLOAD] Fetching {url} -> {out_path}")
    tmp = out_path + ".part"
    req = urllib.request.Request(url, headers={"User-Agent": "RoundMap508-GTAM/1.0"})
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=45) as r, open(tmp, "wb") as f:
        tot = int(r.headers.get("Content-Length") or 0)
        got = 0
        last = 0.0
        while True:
            chunk = r.read(262144)
            if not chunk:
                break
            f.write(chunk)
            got += len(chunk)
            if time.time() - last >= 4.0:
                last = time.time()
                pct = (got * 100.0 / tot) if tot else 0.0
                spd = (got / 1048576.0) / max(0.1, time.time() - t0)
                print(f"  {got/1048576:.1f}/{tot/1048576:.1f} MB ({pct:.1f}%) @ {spd:.2f} MB/s", flush=True)
    os.replace(tmp, out_path)
    print(f"[DOWNLOAD] Done in {time.time() - t0:.1f}s")
    return out_path


def write_mapfont_gtf(charset: set, out_font_path: str, px_size: int = 20):
    """Build compact GTF1 2-bit anti-aliased Chinese bitmap font covering 100% of labels + GB2312 Level-1 + ASCII."""
    from PIL import Image, ImageDraw, ImageFont

    font_candidates = [
        r"C:\Windows\Fonts\msyhbd.ttc",
        r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
        "/usr/share/fonts/noto-cjk/NotoSansCJK-Bold.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Bold.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    ]
    font_path = next((p for p in font_candidates if os.path.exists(p)), None)
    if not font_path:
        print("[FONT] Warning: No CJK font found, skipping mapfont.bin", flush=True)
        return None

    # Always include printable ASCII + common punctuation + GB2312 Level-1 (3755 common Hanzi)
    full_chars = set(charset)
    for cp in range(0x20, 0x7F):
        full_chars.add(chr(cp))
    for ch in "·•—–（）《》【】、，。：；！？/+-":
        full_chars.add(ch)
    for q in range(0xB0, 0xD8):
        for w in range(0xA1, 0xFF):
            if q == 0xD7 and w >= 0xFA:
                continue
            try:
                full_chars.add(bytes([q, w]).decode("gb2312"))
            except Exception:
                pass

    cps = sorted(ord(c) for c in full_chars if c and ord(c) >= 0x20)
    font = ImageFont.truetype(font_path, px_size)

    # Probe canonical ascender baseline on a tall Chinese + Latin sample
    canvas_sz = px_size + 14
    origin_y = 4
    glyph_entries = []
    bitmap_pool = bytearray()

    for cp in cps:
        ch = chr(cp)
        try:
            adv = int(round(font.getlength(ch)))
        except Exception:
            adv = px_size
        adv = max(1, min(255, adv))

        if cp == 0x20:
            glyph_entries.append((cp, len(bitmap_pool), 0, 0, 0, 0, max(5, adv)))
            continue

        img = Image.new("L", (canvas_sz, canvas_sz), 0)
        dr = ImageDraw.Draw(img)
        dr.text((2, origin_y), ch, fill=255, font=font)
        bbox = img.getbbox()
        if not bbox:
            glyph_entries.append((cp, len(bitmap_pool), 0, 0, 0, 0, adv))
            continue

        x0, y0, x1, y1 = bbox
        gw = x1 - x0
        gh = y1 - y0
        if gw > 40 or gh > 40:
            continue
        x_off = max(-120, min(120, x0 - 2))
        y_off = max(-120, min(120, y0 - origin_y))

        bpr = (gw + 3) // 4
        data_off = len(bitmap_pool)
        px = img.load()
        for r in range(gh):
            for bx in range(bpr):
                byte_v = 0
                for sub in range(4):
                    cx = x0 + bx * 4 + sub
                    if cx < x1:
                        v = px[cx, y0 + r]
                        # 2-bit gamma-tuned quantization (crisp legibility at 20px!)
                        lvl = 3 if v >= 192 else (2 if v >= 116 else (1 if v >= 48 else 0))
                        byte_v |= (lvl << (6 - 2 * sub))
                bitmap_pool.append(byte_v)

        glyph_entries.append((cp, data_off, gw, gh, x_off, y_off, adv))

    os.makedirs(os.path.dirname(os.path.abspath(out_font_path)), exist_ok=True)
    tmp = out_font_path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(struct.pack("<4sHHII", b"GTF1", 1, px_size, len(glyph_entries), len(bitmap_pool)))
        for cp, doff, gw, gh, xo, yo, adv in glyph_entries:
            f.write(struct.pack("<IIBBbbB3x", cp, doff, gw, gh, xo, yo, adv))
        f.write(bitmap_pool)
    os.replace(tmp, out_font_path)
    sz = os.path.getsize(out_font_path)
    print(
        f"[FONT] Wrote {out_font_path} ({sz/1024.0:.1f} KB) | "
        f"glyphs={len(glyph_entries)} px={px_size} src={os.path.basename(font_path)}",
        flush=True,
    )
    return {"bytes": sz, "glyphs": len(glyph_entries), "pxSize": px_size}


def write_gtam(extractor: GtaMapExtractor, out_path: str, region_name: str, write_font: bool = True):
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    all_keys = sorted(set(extractor.tile_polys.keys()) | set(extractor.tile_lines.keys()) | set(extractor.tile_labels.keys()))
    print(f"[PACK] Encoding {len(all_keys)} non-empty z{ZOOM} tiles (GTAM v2 + labels) into {out_path} ...", flush=True)

    encoded_tiles = []
    total_features = 0
    total_polys = 0
    total_lines = 0
    total_labels = 0
    used_chars = set()

    for key in all_keys:
        tx = (key >> 16) & 0xFFFF
        ty = key & 0xFFFF
        raw_polys = extractor.tile_polys.get(key, [])
        raw_lines = extractor.tile_lines.get(key, [])
        raw_labels = extractor.tile_labels.get(key, [])

        # Cap buildings to largest MAX_BLDGS_PER_TILE per 2.2km tile so ultra-dense urban cores stay crisp & fast
        non_bldg = [p for p in raw_polys if p[0] != POLY_BUILDING]
        bldgs = [p for p in raw_polys if p[0] == POLY_BUILDING]
        if len(bldgs) > MAX_BLDGS_PER_TILE:
            bldgs.sort(key=lambda p: p[2], reverse=True)
            bldgs = bldgs[:MAX_BLDGS_PER_TILE]
        non_bldg.sort(key=lambda p: (p[0], -p[2]))
        polys = non_bldg[:max(0, MAX_POLYS_PER_TILE - len(bldgs))] + bldgs

        if len(raw_lines) > MAX_LINES_PER_TILE:
            raw_lines.sort(key=lambda l: (l[0], len(l[2])), reverse=True)
            raw_lines = raw_lines[:MAX_LINES_PER_TILE]
        raw_lines.sort(key=lambda l: l[0])

        # Deduplicate & spatially spread per-tile labels (highest priority + longest road / largest building wins!)
        dedup_map = {}
        for kind, prio, lx, ly, score, text in raw_labels:
            prev = dedup_map.get(text)
            if prev is None or (prio, score) > (prev[1], prev[4]):
                dedup_map[text] = (kind, prio, lx, ly, score, text)
        cand_labels = sorted(dedup_map.values(), key=lambda x: (x[1], x[4]), reverse=True)
        labels = []
        for item in cand_labels:
            if len(labels) >= MAX_LABELS_PER_TILE:
                break
            kind, prio, lx, ly, score, text = item
            # Prevent tight stacking of nearby minor buildings within ~65m inside a tile
            too_close = False
            min_d2 = (140 * 140) if kind == LBL_BUILDING else (85 * 85)
            for _k, _p, ox, oy, _s, _t in labels:
                dx = lx - ox
                dy = ly - oy
                if dx * dx + dy * dy < min_d2:
                    too_close = True
                    break
            if too_close:
                continue
            labels.append(item)

        if not polys and not raw_lines and not labels:
            continue

        poly_buf = bytearray()
        for layer, flags, _area, pts in polys:
            n = len(pts)
            poly_buf += struct.pack("<BBH", layer, flags, n)
            flat = [v for xy in pts for v in xy]
            poly_buf += struct.pack(f"<{n * 2}h", *flat)

        line_buf = bytearray()
        for layer, flags, pts in raw_lines:
            n = len(pts)
            line_buf += struct.pack("<BBH", layer, flags, n)
            flat = [v for xy in pts for v in xy]
            line_buf += struct.pack(f"<{n * 2}h", *flat)

        label_buf = bytearray()
        kept_lbls = 0
        for kind, prio, lx, ly, _score, text in labels:
            tb = text.encode("utf-8")
            if not tb or len(tb) > 48:
                continue
            if len(label_buf) + 8 + len(tb) > 65500:
                break
            label_buf += struct.pack("<BBhhBB", kind, prio, lx, ly, len(tb), 0)
            label_buf += tb
            kept_lbls += 1
            for ch in text:
                used_chars.add(ch)

        lbl_meta = (kept_lbls & 0xFFFF) | ((len(label_buf) & 0xFFFF) << 16)
        thdr = struct.pack("<HHIII", len(polys), len(raw_lines), len(poly_buf), len(line_buf), lbl_meta)
        payload = bytes(thdr) + bytes(poly_buf) + bytes(line_buf) + bytes(label_buf)
        feat_cnt = len(polys) + len(raw_lines) + kept_lbls
        encoded_tiles.append((tx, ty, payload, feat_cnt))
        total_features += feat_cnt
        total_polys += len(polys)
        total_lines += len(raw_lines)
        total_labels += kept_lbls

    tile_count = len(encoded_tiles)
    index_offset = 64
    data_offset = index_offset + tile_count * 16

    name_bytes = region_name.encode("utf-8")[:15]
    name_bytes = name_bytes + b"\x00" * (16 - len(name_bytes))

    min_lat_e7 = int(round(extractor.min_lat * 1e7))
    max_lat_e7 = int(round(extractor.max_lat * 1e7))
    min_lon_e7 = int(round(extractor.min_lon * 1e7))
    max_lon_e7 = int(round(extractor.max_lon * 1e7))

    header = struct.pack(
        "<4sHHIIIiiiiII16sI",
        b"GTAM",
        2,  # GTAM v2 (backward-compatible polygons+polylines + per-tile labels!)
        ZOOM,
        tile_count,
        index_offset,
        data_offset,
        min_lat_e7,
        max_lat_e7,
        min_lon_e7,
        max_lon_e7,
        1,  # flags bit0 = has labels
        total_features,
        name_bytes,
        0,
    )
    assert len(header) == 64

    tmp_out = out_path + ".tmp"
    with open(tmp_out, "wb") as f:
        f.write(header)
        cur_off = data_offset
        for tx, ty, payload, feat_cnt in encoded_tiles:
            f.write(struct.pack("<HHIII", tx, ty, cur_off, len(payload), min(0xFFFF, feat_cnt)))
            cur_off += len(payload)
        for _tx, _ty, payload, _fc in encoded_tiles:
            f.write(payload)
    os.replace(tmp_out, out_path)

    sz_bytes = os.path.getsize(out_path)
    sz_mb = sz_bytes / 1048576.0
    print(
        f"[OK] Wrote {out_path} ({sz_mb:.2f} MB) | v2 tiles={tile_count} | "
        f"polys={total_polys} lines={total_lines} labels={total_labels} total={total_features} | "
        f"unique_chars={len(used_chars)} | "
        f"bbox=({extractor.min_lon:.3f},{extractor.min_lat:.3f})-({extractor.max_lon:.3f},{extractor.max_lat:.3f})",
        flush=True,
    )

    if write_font:
        font_out = os.path.join(os.path.dirname(os.path.abspath(out_path)), "mapfont.bin")
        write_mapfont_gtf(used_chars, font_out, px_size=20)
    return {
        "bytes": sz_bytes,
        "tiles": tile_count,
        "polys": total_polys,
        "lines": total_lines,
        "labels": total_labels,
        "features": total_features,
        "bbox": [
            round(extractor.min_lon, 4),
            round(extractor.min_lat, 4),
            round(extractor.max_lon, 4),
            round(extractor.max_lat, 4),
        ],
    }, used_chars


def render_verify_png(gtam_path: str, lon: float, lat: float, out_png: str, ppm: float = 0.72):
    """Verify .gtam binary by decoding via exact ESP32-P4 algorithm and rendering a 720x720 GTA preview PNG."""
    from PIL import Image, ImageDraw

    with open(gtam_path, "rb") as f:
        hdr = f.read(64)
        magic, ver, zoom, tcnt, idx_off, data_off, minla, maxla, minlo, maxlo, flags, totf, rname, _ = struct.unpack(
            "<4sHHIIIiiiiII16sI", hdr
        )
        assert magic == b"GTAM" and ver in (1, 2)
        f.seek(idx_off)
        idx_raw = f.read(tcnt * 16)
        index = {}
        for i in range(tcnt):
            tx, ty, off, sz, meta = struct.unpack_from("<HHIII", idx_raw, i * 16)
            index[(tx, ty)] = (off, sz)

        cx_f, cy_f = lonlat_to_tile_f(lon, lat)
        ctx_i, cty_i = int(math.floor(cx_f)), int(math.floor(cy_f))
        tile_m = 40075016.686 * math.cos(math.radians(lat)) / (1 << zoom)
        px_per_tile = tile_m * ppm * 2.0  # native 720 scale

        W = H = 720
        img = Image.new("RGB", (W, H), (5, 7, 9))
        draw = ImageDraw.Draw(img)

        poly_cols = {
            POLY_WOOD:     ((28, 80, 43), None),
            POLY_PARK:     ((38, 107, 58), (15, 46, 24)),
            POLY_WATER:    ((30, 96, 172), (12, 44, 82)),
            POLY_BUILDING: ((22, 27, 34), (46, 57, 73)),
        }
        line_style = {
            LINE_WATERWAY:  ((30, 96, 172), None, 4),
            LINE_RAIL:      ((73, 84, 99), None, 2),
            LINE_MINOR:     ((73, 82, 96), (4, 6, 8), 4),
            LINE_TERTIARY:  ((120, 132, 150), (4, 6, 8), 7),
            LINE_SECONDARY: ((156, 168, 184), (4, 6, 8), 10),
            LINE_PRIMARY:   ((200, 211, 223), (3, 5, 7), 13),
            LINE_MOTORWAY:  ((224, 232, 240), (3, 5, 7), 15),
            LINE_BRIDGE:    ((230, 238, 246), (5, 7, 9), 12),
        }

        all_polys = []
        all_lines = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                entry = index.get((ctx_i + dx, cty_i + dy))
                if not entry:
                    continue
                off, sz = entry
                f.seek(off)
                buf = f.read(sz)
                pcnt, lcnt, pbytes, lbytes, _ = struct.unpack_from("<HHIII", buf, 0)
                pos = 16
                for _ in range(pcnt):
                    layer, flg, n = struct.unpack_from("<BBH", buf, pos)
                    pos += 4
                    vals = struct.unpack_from(f"<{n*2}h", buf, pos)
                    pos += n * 4
                    pts = []
                    for j in range(0, n * 2, 2):
                        gx = (ctx_i + dx) + vals[j] / 4096.0
                        gy = (cty_i + dy) + vals[j + 1] / 4096.0
                        sx = W * 0.5 + (gx - cx_f) * px_per_tile
                        sy = H * 0.5 + (gy - cy_f) * px_per_tile
                        pts.append((sx, sy))
                    all_polys.append((layer, flg, pts))
                for _ in range(lcnt):
                    layer, flg, n = struct.unpack_from("<BBH", buf, pos)
                    pos += 4
                    vals = struct.unpack_from(f"<{n*2}h", buf, pos)
                    pos += n * 4
                    pts = []
                    for j in range(0, n * 2, 2):
                        gx = (ctx_i + dx) + vals[j] / 4096.0
                        gy = (cty_i + dy) + vals[j + 1] / 4096.0
                        sx = W * 0.5 + (gx - cx_f) * px_per_tile
                        sy = H * 0.5 + (gy - cy_f) * px_per_tile
                        pts.append((sx, sy))
                    all_lines.append((layer, flg, pts))

        all_polys.sort(key=lambda x: x[0])
        for layer, flg, pts in all_polys:
            fill, outl = poly_cols[layer]
            draw.polygon(pts, fill=fill, outline=(outl if (flg & 1) else None))

        all_lines.sort(key=lambda x: x[0])
        for layer, flg, pts in all_lines:
            col, case_col, w = line_style[layer]
            if case_col:
                draw.line(pts, fill=case_col, width=w + 3, joint="curve")
            draw.line(pts, fill=col, width=w, joint="curve")

        img.save(out_png)
        print(f"[VERIFY] Rendered {out_png} ({len(all_polys)} polys, {len(all_lines)} lines around {lat:.4f},{lon:.4f})")


def main():
    ap = argparse.ArgumentParser(description="Build .gtam v1 offline GTA vector map for ESP32-P4 5.08\" TF card")
    ap.add_argument("--region", default="", help="Geofabrik China province (e.g. guangdong, hainan, fujian, zhejiang)")
    ap.add_argument("--pbf", default="", help="Local .osm.pbf input file path")
    ap.add_argument("--out", required=True, help="Output .gtam file path")
    ap.add_argument("--name", default="", help="Region display name (max 15 ASCII/UTF-8 bytes)")
    ap.add_argument("--bbox", default="", help="Optional clip bbox: minLon,minLat,maxLon,maxLat")
    ap.add_argument("--cache-dir", default=os.path.join(os.path.dirname(__file__), "cache"))
    ap.add_argument("--verify", action="store_true", help="Render Dongguan & Guangzhou verification PNGs from output .gtam")
    args = ap.parse_args()

    pbf_path = args.pbf
    if not pbf_path:
        if not args.region:
            ap.error("Specify either --pbf or --region")
        pbf_path = download_region(args.region, args.cache_dir)

    bbox = None
    if args.bbox:
        parts = [float(x.strip()) for x in args.bbox.split(",")]
        if len(parts) != 4:
            ap.error("--bbox must be minLon,minLat,maxLon,maxLat")
        bbox = tuple(parts)

    region_name = args.name or (args.region.capitalize() if args.region else os.path.splitext(os.path.basename(args.out))[0])

    out_abs = os.path.abspath(args.out)
    pbf_abs = os.path.abspath(pbf_path)
    print(f"[START] Parsing {pbf_abs} -> {out_abs} (region='{region_name}', bbox={bbox})", flush=True)
    t0 = time.time()
    ext = GtaMapExtractor(bbox=bbox)
    orig_cwd = os.getcwd()
    try:
        # Avoid Windows ANSI path issue in C++ libosmium when parent directory has non-ASCII characters
        os.chdir(os.path.dirname(pbf_abs))
        ext.apply_file(os.path.basename(pbf_abs), locations=True, idx="flex_mem")
    finally:
        os.chdir(orig_cwd)
    print(f"[PARSE DONE] {time.time() - t0:.1f}s | stats={dict(ext.stats)}", flush=True)

    write_gtam(ext, out_abs, region_name)

    if args.verify:
        out_dir = os.path.dirname(out_abs)
        render_verify_png(out_abs, 113.7495, 23.0148, os.path.join(out_dir, "verify_dongguan.png"))
        render_verify_png(out_abs, 113.3290, 23.1120, os.path.join(out_dir, "verify_guangzhou.png"))


if __name__ == "__main__":
    main()
