#!/usr/bin/env python3
"""Build the Powai Gazebo world from OpenStreetMap and elevation tiles.

Inputs  (../data):  powai.osm, dem_14_<x>_<y>.png (Terrarium encoding)
Outputs:            ../worlds/powai.sdf, ../models/powai_terrain/,
                    ../data/world_info.json, ../data/preview_top.png
Needs: numpy pillow shapely mapbox-earcut
"""
import json
import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

import mapbox_earcut
import numpy as np
import shapely
from PIL import Image, ImageDraw
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import linemerge, polygonize, unary_union

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'data'
MODEL = ROOT / 'models' / 'powai_terrain'
MESHES = MODEL / 'meshes'

LAT0, LON0 = 19.1220, 72.9080                      # world origin
BOUNDS = (72.9000, 19.1150, 72.9160, 19.1290)      # lon/lat of the map extract
M_LAT = 110_700.0
M_LON = 111_320.0 * math.cos(math.radians(LAT0))
GRID = 12.0                                        # terrain spacing, metres
rng = random.Random(7)


def to_xy(lat, lon):
    """Geodetic to local ENU metres (x east, y north)."""
    return ((lon - LON0) * M_LON, (lat - LAT0) * M_LAT)


def to_utm43(x, y):
    """Local metres to UTM zone 43N (WGS84), exactly, to line up with the height raster."""
    lat, lon = LAT0 + y / M_LAT, LON0 + x / M_LON
    a, e2, k0 = 6378137.0, 0.00669437999014, 0.9996
    phi, lam = math.radians(lat), math.radians(lon - 75.0)
    n = a / math.sqrt(1 - e2 * math.sin(phi) ** 2)
    t, c, aa = math.tan(phi) ** 2, e2 / (1 - e2) * math.cos(phi) ** 2, math.cos(phi) * lam
    m = a * ((1 - e2 / 4 - 3 * e2 ** 2 / 64 - 5 * e2 ** 3 / 256) * phi
             - (3 * e2 / 8 + 3 * e2 ** 2 / 32 + 45 * e2 ** 3 / 1024) * math.sin(2 * phi)
             + (15 * e2 ** 2 / 256 + 45 * e2 ** 3 / 1024) * math.sin(4 * phi)
             - 35 * e2 ** 3 / 3072 * math.sin(6 * phi))
    ep = e2 / (1 - e2)
    easting = k0 * n * (aa + (1 - t + c) * aa ** 3 / 6 + (5 - 18 * t + t ** 2 + 72 * c - 58 * ep) * aa ** 5 / 120) + 500000
    northing = k0 * (m + n * math.tan(phi) * (aa ** 2 / 2 + (5 - t + 9 * c + 4 * c ** 2) * aa ** 4 / 24
                                              + (61 - 58 * t + t ** 2 + 600 * c - 330 * ep) * aa ** 6 / 720))
    return easting, northing


class OpenHeights:
    """Building heights from Google's Open Buildings 2.5D Temporal Dataset (2023, CC BY 4.0 / ODbL),
    a satellite-based estimate at about 4 m resolution. See scripts/fetch_open_buildings.py."""

    def __init__(self):
        d = np.load(DATA / 'open_buildings_2023.npz')
        self.height, self.presence = d['height'].astype(np.float32), d['presence'].astype(np.float32)
        self.e0, self.n1, self.px = float(d['easting0']), float(d['northing1']), float(d['pixel'])

    def of(self, poly):
        """Median height (m) of the building pixels inside a footprint, or None."""
        pts = [to_utm43(x, y) for x, y in poly.exterior.coords]
        c = [(e - self.e0) / self.px for e, _ in pts]
        r = [(self.n1 - n) / self.px for _, n in pts]
        c0, c1, r0, r1 = int(min(c)), int(max(c)) + 1, int(min(r)), int(max(r)) + 1
        if c0 < 0 or r0 < 0 or c1 >= self.height.shape[1] or r1 >= self.height.shape[0]:
            return None
        cc, rr = np.meshgrid(np.arange(c0, c1) + 0.5, np.arange(r0, r1) + 0.5)
        inside = shapely.contains_xy(Polygon(zip(c, r)), cc, rr)
        values = self.height[r0:r1, c0:c1][inside & (self.presence[r0:r1, c0:c1] > 0.5)]
        return float(np.median(values)) if values.size >= 4 else None


# ---------------------------------------------------------------- elevation
class Dem:
    Z = 14

    def __init__(self):
        self.tiles = {}
        for p in DATA.glob(f'dem_{self.Z}_*.png'):
            _, _, tx, ty = p.stem.split('_')
            a = np.asarray(Image.open(p).convert('RGB'), dtype=np.float64)
            self.tiles[int(tx), int(ty)] = a[..., 0] * 256 + a[..., 1] + a[..., 2] / 256 - 32768

    def _pixel(self, px, py):
        tile = self.tiles[px // 256, py // 256]
        return tile[py % 256, px % 256]

    def height(self, x, y):
        lat, lon = LAT0 + y / M_LAT, LON0 + x / M_LON
        n = 2 ** self.Z
        px = (lon + 180) / 360 * n * 256 - 0.5
        py = (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * n * 256 - 0.5
        i, j = int(px), int(py)
        fx, fy = px - i, py - j
        return ((self._pixel(i, j) * (1 - fx) + self._pixel(i + 1, j) * fx) * (1 - fy)
                + (self._pixel(i, j + 1) * (1 - fx) + self._pixel(i + 1, j + 1) * fx) * fy)


class Terrain:
    """Regular grid of heights relative to the origin, with flat water."""

    def __init__(self, dem, water):
        x0, y0 = to_xy(BOUNDS[1], BOUNDS[0])
        x1, y1 = to_xy(BOUNDS[3], BOUNDS[2])
        self.xs = np.arange(x0, x1 + GRID, GRID)
        self.ys = np.arange(y0, y1 + GRID, GRID)
        z = np.array([[dem.height(x, y) for x in self.xs] for y in self.ys])
        for _ in range(3):  # the source data is noisy over buildings
            p = np.pad(z, 1, mode='edge')
            z = sum(p[1 + di:p.shape[0] - 1 + di, 1 + dj:p.shape[1] - 1 + dj]
                    for di in (-1, 0, 1) for dj in (-1, 0, 1)) / 9
        self.elevation = float(dem.height(0, 0))
        self.z = z - self.elevation
        self.water_levels = []
        for poly in water:
            inside = np.array([[poly.buffer(GRID * 0.75).contains(Point(x, y))
                                for x in self.xs] for y in self.ys])
            if not inside.any():
                continue
            level = float(np.percentile(self.z[inside], 10))
            self.z[inside] = level - 1.5
            self.water_levels.append((poly, level))

    def at(self, x, y):
        """Height on the same triangles the mesh uses."""
        fx = min(max((x - self.xs[0]) / GRID, 0), len(self.xs) - 1.001)
        fy = min(max((y - self.ys[0]) / GRID, 0), len(self.ys) - 1.001)
        i, j = int(fx), int(fy)
        u, v = fx - i, fy - j
        z = self.z
        if u >= v:
            return float(z[j, i] + u * (z[j, i + 1] - z[j, i]) + v * (z[j + 1, i + 1] - z[j, i + 1]))
        return float(z[j, i] + v * (z[j + 1, i] - z[j, i]) + u * (z[j + 1, i + 1] - z[j + 1, i]))


# ---------------------------------------------------------------- meshes
TILE = 12.8   # metres covered by one facade or roof texture (4 windows wide, 4 floors high)


class Mesh:
    """Flat shaded triangle soup written as OBJ, with texture coordinates where given."""

    def __init__(self):
        self.tris, self.uvs = [], []

    def tri(self, a, b, c, uv=None):
        self.tris.append((a, b, c))
        self.uvs.append(uv)

    def quad(self, a, b, c, d, uv=None):
        self.tri(a, b, c, uv and (uv[0], uv[1], uv[2]))
        self.tri(a, c, d, uv and (uv[0], uv[2], uv[3]))

    def write(self, name):
        v, vt, n, f = [], [], [], []
        textured = any(u is not None for u in self.uvs)
        for t, uv in zip(self.tris, self.uvs):
            a, b, c = (np.array(p, dtype=float) for p in t)
            normal = np.cross(b - a, c - a)
            length = np.linalg.norm(normal)
            if length < 1e-9:
                continue
            normal /= length
            n.append('vn %.4f %.4f %.4f' % tuple(normal))
            v.extend('v %.3f %.3f %.3f' % tuple(p) for p in (a, b, c))
            i, k = len(v) - 2, len(n)
            if textured:
                vt.extend('vt %.4f %.4f' % tuple(q) for q in (uv or ((0, 0), (0, 0), (0, 0))))
                j = len(vt) - 2
                f.append(f'f {i}/{j}/{k} {i + 1}/{j + 1}/{k} {i + 2}/{j + 2}/{k}')
            else:
                f.append(f'f {i}//{k} {i + 1}//{k} {i + 2}//{k}')
        (MESHES / f'{name}.obj').write_text('\n'.join([f'o {name}'] + v + vt + n + f) + '\n')
        return len(f)


# ---------------------------------------------------------------- OSM
def load_osm():
    root = ET.parse(DATA / 'powai.osm').getroot()
    nodes, trees = {}, []
    for e in root.findall('node'):
        xy = to_xy(float(e.get('lat')), float(e.get('lon')))
        nodes[e.get('id')] = xy
        if any(t.get('k') == 'natural' and t.get('v') == 'tree' for t in e.findall('tag')):
            trees.append(xy)
    ways, tags = {}, {}
    for w in root.findall('way'):
        ways[w.get('id')] = [nodes[n.get('ref')] for n in w.findall('nd') if n.get('ref') in nodes]
        tags[w.get('id')] = {t.get('k'): t.get('v') for t in w.findall('tag')}
    areas, roads = [], []
    for wid, pts in ways.items():
        g = tags[wid]
        closed = len(pts) > 3 and pts[0] == pts[-1]
        if 'highway' in g and len(pts) > 1:
            roads.append((pts, g))
        elif closed:
            poly = Polygon(pts)
            if poly.is_valid:
                areas.append((poly, g))
    for rel in root.findall('relation'):
        g = {t.get('k'): t.get('v') for t in rel.findall('tag')}
        if g.get('type') != 'multipolygon':
            continue
        rings = {}
        for role in ('outer', 'inner'):
            lines = [LineString(ways[m.get('ref')]) for m in rel.findall('member')
                     if m.get('type') == 'way' and m.get('role') == role and m.get('ref') in ways]
            merged = linemerge(lines) if len(lines) > 1 else (lines[0] if lines else None)
            rings[role] = list(polygonize(merged)) if merged is not None else []
        holes = unary_union(rings['inner']) if rings['inner'] else None
        for poly in rings['outer']:
            if holes is not None:
                poly = poly.difference(holes)
            for part in getattr(poly, 'geoms', [poly]):
                areas.append((part, g))
    return areas, roads, trees


def triangulate(poly):
    """Return counter-clockwise triangles (2D) covering a polygon with holes."""
    rings = [list(poly.exterior.coords)[:-1]] + [list(r.coords)[:-1] for r in poly.interiors]
    verts = np.array([p for r in rings for p in r], dtype=np.float64)
    ends = np.cumsum([len(r) for r in rings]).astype(np.uint32)
    idx = mapbox_earcut.triangulate_float64(verts, ends)
    out = []
    for k in range(0, len(idx), 3):
        a, b, c = (verts[idx[k + i]] for i in range(3))
        if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) < 0:
            b, c = c, b
        out.append((a, b, c))
    return out


OPEN_HEIGHTS = OpenHeights()
sources = {'osm': 0, 'open_buildings': 0, 'guess': 0}


def building_height(tags, area, poly=None):
    for key, scale in (('height', 1.0), ('building:levels', 3.2)):
        try:
            value = float(tags[key].split()[0]) * scale
            sources['osm'] += 1
            return value
        except (KeyError, ValueError, IndexError):
            pass
    measured = OPEN_HEIGHTS.of(poly) if poly is not None else None
    if measured is not None and measured >= 3.0:
        sources['open_buildings'] += 1
        return measured
    sources['guess'] += 1
    kind = tags.get('building', 'yes')
    if kind in ('apartments', 'residential') and area > 150:
        return rng.uniform(8, 16) * 3.2
    if kind in ('house', 'hut', 'shed', 'garage', 'roof') or area < 60:
        return rng.uniform(3.2, 6.4)
    return rng.uniform(3, 7) * 3.2


def add_building(mesh, poly, ground, height, roofs=None):
    poly = poly.simplify(0.3)
    if poly.is_empty or poly.geom_type != 'Polygon':
        return
    coords = list(poly.exterior.coords)
    heights = [ground.at(x, y) for x, y in coords]
    base, top = min(heights) - 0.5, max(heights) + height
    for ring, is_hole in [(poly.exterior, False)] + [(r, True) for r in poly.interiors]:
        pts = list(ring.coords)
        if ring.is_ccw == is_hole:  # outer walls CCW, holes CW => normals face out
            pts.reverse()
        run = 0.0
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            length = math.hypot(bx - ax, by - ay)
            u0, u1, v1 = run / TILE, (run + length) / TILE, (top - base) / TILE
            mesh.quad((ax, ay, base), (bx, by, base), (bx, by, top), (ax, ay, top),
                      uv=((u0, 0), (u1, 0), (u1, v1), (u0, v1)))
            run += length
    target = roofs if roofs is not None else mesh
    for a, b, c in triangulate(poly):
        target.tri((*a, top), (*b, top), (*c, top),
                   uv=tuple((p[0] / TILE, p[1] / TILE) for p in (a, b, c)))


ROAD_WIDTH = {'motorway': 14, 'trunk': 14, 'primary': 12, 'secondary': 10, 'tertiary': 8,
              'residential': 6, 'service': 4, 'footway': 2, 'path': 2, 'steps': 2}


def add_road(mesh, pts, width, ground, markings=False):
    line = LineString(pts)
    n = max(int(line.length // 6), 1)
    samples = [np.array(line.interpolate(i / n, normalized=True).coords[0]) for i in range(n + 1)]
    edges, along = [], [0.0]
    for i, p in enumerate(samples):
        if i:
            along.append(along[-1] + float(np.linalg.norm(p - samples[i - 1])))
        d = samples[min(i + 1, n)] - samples[max(i - 1, 0)]
        d = d / (np.linalg.norm(d) or 1)
        side = np.array([-d[1], d[0]]) * width / 2
        left, right = p + side, p - side
        z = max(ground.at(*left), ground.at(*right), ground.at(*p)) + 0.2
        edges.append(((left[0], left[1], z), (right[0], right[1], z)))
    for k, ((l0, r0), (l1, r1)) in enumerate(zip(edges, edges[1:])):
        d0, d1 = along[k] / 4.0, along[k + 1] / 4.0  # the marking texture repeats every 4 m
        mesh.quad(r0, r1, l1, l0, uv=((0, d0), (0, d1), (1, d1), (1, d0)) if markings else None)


def add_tree(trunks, crowns, x, y, ground):
    z = ground.at(x, y)
    h = rng.uniform(5, 9)
    r = h * 0.3
    ring = [(math.cos(k * math.pi / 3), math.sin(k * math.pi / 3)) for k in range(7)]
    for (ax, ay), (bx, by) in zip(ring, ring[1:]):
        trunks.quad((x + ax * 0.25, y + ay * 0.25, z), (x + bx * 0.25, y + by * 0.25, z),
                    (x + bx * 0.25, y + by * 0.25, z + h * 0.45), (x + ax * 0.25, y + ay * 0.25, z + h * 0.45))
    # low-poly ball: 4 rings of 8 points, each pushed in or out a little
    centre = (x, y, z + h * 0.68)
    lats = (-0.9, -0.3, 0.3, 0.9)
    pts = [[(centre[0] + r * math.cos(la) * math.cos(k * math.pi / 4) * (j := rng.uniform(0.85, 1.15)),
             centre[1] + r * math.cos(la) * math.sin(k * math.pi / 4) * j,
             centre[2] + r * 0.85 * math.sin(la) * j) for k in range(8)] for la in lats]
    bottom, top = (centre[0], centre[1], centre[2] - r * 0.85), (centre[0], centre[1], centre[2] + r * 0.85)
    for k in range(8):
        k2 = (k + 1) % 8
        crowns.tri(bottom, pts[0][k2], pts[0][k])
        crowns.tri(top, pts[3][k], pts[3][k2])
        for i in range(3):
            crowns.quad(pts[i][k], pts[i][k2], pts[i + 1][k2], pts[i + 1][k])


def scatter(poly, count):
    minx, miny, maxx, maxy = poly.bounds
    found = 0
    for _ in range(count * 6):
        p = Point(rng.uniform(minx, maxx), rng.uniform(miny, maxy))
        if poly.contains(p):
            yield p.x, p.y
            found += 1
            if found >= count:
                return


def find_spawn(obstacles, ground):
    """Nearest flat, open spot (>= 18 m from buildings, water, trees) to the origin."""
    for radius in range(0, 500, 10):
        for k in range(max(radius // 5, 1)):
            a = 2 * math.pi * k / max(radius // 5, 1)
            x, y = radius * math.cos(a), radius * math.sin(a)
            flat = max(abs(ground.at(x + dx, y + dy) - ground.at(x, y))
                       for dx in (-8, 8) for dy in (-8, 8)) < 1.5
            if flat and obstacles.distance(Point(x, y)) > 18:
                return x, y
    raise RuntimeError('no open spawn area found')


# ---------------------------------------------------------------- textures
def seamless_noise(size, seed, detail):
    """Soft noise that tiles without seams (0..1); a smaller `detail` gives larger blotches."""
    r = np.random.default_rng(seed)
    spectrum = np.fft.fft2(r.normal(size=(size, size)))
    f = np.hypot(*np.meshgrid(np.fft.fftfreq(size), np.fft.fftfreq(size)))
    out = np.real(np.fft.ifft2(spectrum * np.exp(-(f / detail) ** 2)))
    return (out - out.min()) / (out.max() - out.min())


def save_png(array, name):
    # Gazebo finds a plain file name next to the world file, but not through model://
    (ROOT / 'worlds' / 'textures').mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.clip(array, 0, 255).astype(np.uint8)).save(ROOT / 'worlds' / 'textures' / f'{name}.png', optimize=True)


WALL_COLOURS = {'buildings_cream': (0.86, 0.79, 0.62), 'buildings_terracotta': (0.72, 0.42, 0.3),
                'buildings_grey': (0.6, 0.62, 0.66), 'buildings_white': (0.9, 0.9, 0.87)}


def make_facade(colour, seed):
    """Four windows by four floors, 12.8 m square: glass, frames, sills and floor bands."""
    size, cell = 512, 128
    r = np.random.default_rng(seed)
    base = np.array(colour) * 255
    img = base + seamless_noise(size, seed, 0.05)[..., None] * 16 - 8 + r.normal(0, 2.5, (size, size, 1))
    for row in range(4):
        for col in range(4):
            x0, y0 = col * cell + 28, row * cell + 26
            img[row * cell:row * cell + 7] *= 0.86                                   # floor band
            img[y0 - 4:y0 + 82, x0 - 4:x0 + 74] = base * 0.78                      # frame
            lit = r.random() < 0.12
            glass = np.array([205, 190, 140]) if lit else np.array([34, 52, 78]) * r.uniform(0.7, 1.5)
            img[y0:y0 + 78, x0:x0 + 70] = glass
            img[y0:y0 + 78, x0 + 33:x0 + 37] = base * 0.78                          # mullion
            img[y0 + 78:y0 + 86, x0 - 8:x0 + 78] = base * 0.62                      # sill
            img[y0:y0 + 16, x0:x0 + 70] = img[y0:y0 + 16, x0:x0 + 70] * 0.8 + 50   # sky reflection
    return img


def make_textures():
    for k, (name, colour) in enumerate(WALL_COLOURS.items()):
        save_png(make_facade(colour, 11 + k), f'facade_{name}')
    n = seamless_noise(256, 3, 0.04)[..., None] * 40 + seamless_noise(256, 4, 0.3)[..., None] * 18
    save_png(np.array([118, 114, 106]) - 25 + n, 'roof')
    g = seamless_noise(256, 5, 0.03)[..., None]
    patches = seamless_noise(256, 6, 0.012)[..., None]
    save_png(np.array([84, 112, 60]) * (0.82 + 0.36 * g) * (0.88 + 0.22 * patches)
             + seamless_noise(256, 7, 0.4)[..., None] * 14 - 7, 'grass')
    r = np.random.default_rng(9)
    road = 54 + r.normal(0, 4, (256, 64, 1)) + seamless_noise(256, 10, 0.08)[:, :64, None] * 10
    road = np.repeat(road, 3, axis=2)
    road[:, 3:5] = (225, 225, 215)       # solid edge lines
    road[:, 59:61] = (225, 225, 215)
    road[:128, 30:34] = (232, 200, 70)   # dashed centre line
    save_png(road, 'asphalt')


# ---------------------------------------------------------------- SDF
def visual(name, colour, collide, texture=None):
    r, g, b = colour
    geom = f'<geometry><mesh><uri>model://powai_terrain/meshes/{name}.obj</uri></mesh></geometry>'
    pbr = (f'<pbr><metal><albedo_map>textures/{texture}.png</albedo_map>'
           '<roughness>0.9</roughness><metalness>0.0</metalness></metal></pbr>') if texture else ''
    if texture:
        r, g, b = 1, 1, 1  # the picture carries the colour
    out = (f'      <visual name="{name}">{geom}\n'
           f'        <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
           f'<specular>0.05 0.05 0.05 1</specular>{pbr}</material>\n      </visual>\n')
    if collide:
        out += f'      <collision name="{name}_collision">{geom}</collision>\n'
    return out


WORLD = '''<?xml version="1.0" encoding="UTF-8"?>
<!-- Generated by scripts/generate_world.py. Map data (c) OpenStreetMap contributors (ODbL). -->
<sdf version="1.9">
  <world name="powai">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>0 3.8e-05 -1.9e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat}</latitude_deg>
      <longitude_deg>{lon}</longitude_deg>
      <elevation>{elevation:.1f}</elevation>
    </spherical_coordinates>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.62 0.75 0.9 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <pose>0 0 500 0 0 0</pose>
      <direction>0.3 0.4 -0.85</direction>
      <diffuse>0.85 0.83 0.78 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <cast_shadows>false</cast_shadows>
    </light>

    <model name="powai_terrain">
      <static>true</static>
      <link name="link">
{visuals}      </link>
    </model>

    <model name="helipad">
      <static>true</static>
      <pose>{sx:.2f} {sy:.2f} {pad_z:.2f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>3</radius><length>0.4</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>3</radius><length>0.4</length></cylinder></geometry>
          <material><ambient>0.95 0.75 0.1 1</ambient><diffuse>0.95 0.75 0.1 1</diffuse></material></visual>
      </link>
    </model>

    <model name="overview_camera">
      <static>true</static>
      <pose>{ox:.2f} {oy:.2f} {oz:.2f} 0 0.62 0.7854</pose>
      <link name="link">
        <sensor name="overview" type="camera">
          <topic>overview/image</topic>
          <update_rate>5</update_rate>
          <always_on>1</always_on>
          <camera>
            <horizontal_fov>1.15</horizontal_fov>
            <image><width>1280</width><height>720</height></image>
            <clip><near>1</near><far>2500</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
  </world>
</sdf>
'''


def main():
    MESHES.mkdir(parents=True, exist_ok=True)
    make_textures()
    (ROOT / 'worlds').mkdir(exist_ok=True)
    areas, roads, tree_points = load_osm()
    water = [p for p, g in areas if g.get('natural') == 'water']
    ground = Terrain(Dem(), water)
    extent = box(ground.xs[0], ground.ys[0], ground.xs[-1], ground.ys[-1])

    layers = {name: Mesh() for name in (
        'terrain', 'water', 'roads', 'paths', 'buildings_cream', 'buildings_terracotta',
        'buildings_grey', 'buildings_white', 'buildings_roofs', 'trunks', 'crowns')}

    xs, ys, z = ground.xs, ground.ys, ground.z
    for j in range(len(ys) - 1):
        for i in range(len(xs) - 1):
            layers['terrain'].quad((xs[i], ys[j], z[j, i]), (xs[i + 1], ys[j], z[j, i + 1]),
                                   (xs[i + 1], ys[j + 1], z[j + 1, i + 1]), (xs[i], ys[j + 1], z[j + 1, i]),
                                   uv=tuple((x / 16, y / 16) for x, y in ((xs[i], ys[j]), (xs[i + 1], ys[j]),
                                                                      (xs[i + 1], ys[j + 1]), (xs[i], ys[j + 1]))))

    for poly, level in ground.water_levels:
        clipped = poly.intersection(extent)
        for part in getattr(clipped, 'geoms', [clipped]):
            for a, b, c in triangulate(part):
                layers['water'].tri((*a, level), (*b, level), (*c, level))

    walls = ['buildings_cream', 'buildings_terracotta', 'buildings_grey', 'buildings_white']
    footprints, n_buildings = [], 0
    for poly, g in areas:
        if 'building' not in g or not extent.contains(poly.centroid):
            continue
        add_building(layers[rng.choice(walls)], poly, ground, building_height(g, poly.area, poly),
                     layers['buildings_roofs'])
        footprints.append(poly)
        n_buildings += 1

    n_roads = 0
    for pts, g in roads:
        clipped = LineString(pts).intersection(extent)
        width = ROAD_WIDTH.get(g['highway'], 5)
        for part in getattr(clipped, 'geoms', [clipped]):
            if part.geom_type == 'LineString' and part.length > 1:
                add_road(layers['paths' if width <= 2 else 'roads'], list(part.coords), width, ground,
                         markings=width > 2)
                n_roads += 1

    built = unary_union(footprints + water)
    spots = list(tree_points)
    for poly, g in areas:
        green = g.get('natural') in ('wood', 'scrub') or g.get('landuse') == 'forest'
        park = g.get('leisure') == 'park'
        if green or park:
            area = poly.intersection(extent)
            spots += list(scatter(area, int(area.area / (90 if green else 260))))
    road_lines = unary_union([LineString(p).buffer(4) for p, _ in roads])
    spots = [s for s in spots if extent.contains(Point(s))
             and not built.contains(Point(s)) and not road_lines.contains(Point(s))][:2500]

    sx, sy = find_spawn(unary_union([built] + [Point(s).buffer(3) for s in spots]), ground)
    for x, y in spots:
        add_tree(layers['trunks'], layers['crowns'], x, y, ground)

    colours = {
        'terrain': (0.38, 0.45, 0.27), 'water': (0.13, 0.33, 0.45), 'roads': (0.2, 0.2, 0.22),
        'paths': (0.62, 0.55, 0.45), 'buildings_cream': (0.86, 0.79, 0.62),
        'buildings_terracotta': (0.72, 0.42, 0.3), 'buildings_grey': (0.6, 0.62, 0.66),
        'buildings_white': (0.9, 0.9, 0.87), 'buildings_roofs': (0.46, 0.45, 0.42), 'trunks': (0.35, 0.22, 0.12), 'crowns': (0.13, 0.36, 0.14)}
    visuals, triangles = '', 0
    for name, mesh in layers.items():
        if not mesh.tris:
            continue
        triangles += mesh.write(name)
        texture = {'terrain': 'grass', 'roads': 'asphalt', 'buildings_roofs': 'roof'}.get(
            name, f'facade_{name}' if name in WALL_COLOURS else None)
        visuals += visual(name, colours[name], name == 'terrain' or name.startswith('buildings'), texture)

    pad_z = max(ground.at(sx + dx, sy + dy) for dx in (-3, 0, 3) for dy in (-3, 0, 3))
    ox, oy = sx - 190, sy - 190
    (ROOT / 'worlds' / 'powai.sdf').write_text(WORLD.format(
        lat=LAT0, lon=LON0, elevation=ground.elevation, visuals=visuals, sx=sx, sy=sy,
        pad_z=pad_z, ox=ox, oy=oy, oz=ground.at(sx, sy) + 190))
    (MODEL / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model><name>powai_terrain</name><version>1.0</version>'
        '<sdf version="1.9">model.sdf</sdf></model>\n')
    (MODEL / 'model.sdf').write_text(
        '<?xml version="1.0"?>\n<sdf version="1.9"><model name="powai_terrain"><static>true</static>'
        f'<link name="link">\n{visuals}</link></model></sdf>\n')

    # Highest surface around the spawn point, so launch files can pick safe altitudes.
    near = Point(sx, sy).buffer(120)
    roof = max([ground.at(*p.centroid.coords[0]) + 55 for p in footprints if p.intersects(near)],
               default=pad_z)
    info = {'origin': {'lat': LAT0, 'lon': LON0, 'elevation_m': round(ground.elevation, 1)},
            'spawn': {'x': round(sx, 2), 'y': round(sy, 2), 'z': round(pad_z + 0.45, 2)},
            'safe_altitude_z': round(max(roof, pad_z + 35), 1),
            'buildings': n_buildings, 'building_height_sources': sources, 'roads': n_roads, 'trees': len(spots), 'triangles': triangles,
            'size_m': [round(float(xs[-1] - xs[0])), round(float(ys[-1] - ys[0]))],
            'relief_m': [round(float(z.min()), 1), round(float(z.max()), 1)]}
    (DATA / 'world_info.json').write_text(json.dumps(info, indent=2) + '\n')
    preview(layers, colours, extent, (sx, sy))
    print(json.dumps(info))


def preview(layers, colours, extent, spawn):
    """Top-down picture of the generated meshes (for the README and quick checks)."""
    minx, miny, maxx, maxy = extent.bounds
    s = 1400 / (maxx - minx)
    img = Image.new('RGB', (1400, int((maxy - miny) * s)))
    draw = ImageDraw.Draw(img)
    for name in ('terrain', 'water', 'paths', 'roads', 'crowns', 'buildings_cream',
                 'buildings_terracotta', 'buildings_grey', 'buildings_white'):
        for tri in layers[name].tris:
            shade = 1.0
            if name == 'terrain':
                shade = 0.8 + min(max(sum(p[2] for p in tri) / 3 / 80, -0.3), 0.6)
            fill = tuple(int(min(c * shade, 1) * 255) for c in colours[name])
            draw.polygon([((p[0] - minx) * s, (maxy - p[1]) * s) for p in tri], fill=fill)
    cx, cy = (spawn[0] - minx) * s, (maxy - spawn[1]) * s
    draw.ellipse([cx - 8, cy - 8, cx + 8, cy + 8], fill=(255, 190, 0), outline=(0, 0, 0))
    img.save(DATA / 'preview_top.png')


if __name__ == '__main__':
    main()
