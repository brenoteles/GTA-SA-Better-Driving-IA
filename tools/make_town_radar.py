"""GTA San Andreas radar/map tiles for the test town (docs/town.json).

Renders the 500 x 500 m SA radar tiles touched by the town's bounding box (+ 60 m) at 512 x 512 RGB (2x supersampled),
packs each as a RenderWare 3.6 D3D9 TXD (radarNN.txd containing texture radarNN) via make_gridmap.txd, and writes a
preview mosaic of the town tiles to docs/town_radar_preview.png.

python tools/make_town_radar.py [out dir]    -> <game>/modloader/RealTrafficFix TownRadar/
"""
import json
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

TOOLS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TOOLS)
sys.path.insert(0, TOOLS)
from make_gridmap import txd  # noqa: E402

DEFAULT_GAME = r'C:\Users\death\Games\GTA\GTA San Andreas'
MOD_NAME = 'RealTrafficFix TownRadar'

WORLD_HALF = 3000.0              # SA radar covers x, y in -3000..3000 m
TILE_M = 500.0                   # 12 x 12 grid of 500 m tiles
GRID_N = 12
MARGIN_M = 60.0                  # padding around road points for tile selection
SHOULDER_M = 1.5                 # extra asphalt width beyond lane_width * total_lanes
TILE_PX = 512                    # output texture size (power of two)
SS = 2                           # 2x supersampling factor

BG_COLOUR = (0xC9, 0xC3, 0xB0)   # #c9c3b0 flat light land colour
ROAD_COLOURS = {
    'freeway': (0x46, 0x48, 0x4E),
    'ramp': (0x46, 0x48, 0x4E),
    'avenue': (0x5A, 0x5D, 0x63),
    'street': (0x70, 0x73, 0x78),
    'round': (0x70, 0x73, 0x78),
    'rural': (0x7A, 0x6D, 0x58),
}
DRAW_ORDER = {'rural': 0, 'street': 1, 'round': 1, 'ramp': 2, 'avenue': 3, 'freeway': 4}
CENTRE_COLOUR = (255, 255, 255)
LIGHT_COLOUR = (0xE5, 0x39, 0x35)
LIGHT_RADIUS_M = 3.0


def tile_bounds(row, col):
    """World (x0, x1, y0, y1) in metres for tile (row, col), row 0 at north (+3000)."""
    x0 = -WORLD_HALF + col * TILE_M
    y1 = WORLD_HALF - row * TILE_M
    return x0, x0 + TILE_M, y1 - TILE_M, y1


def town_bbox(roads, margin=MARGIN_M):
    """Bounding box (x0, x1, y0, y1) of all road points expanded by margin metres."""
    xs = [p[0] for r in roads for p in r['points']]
    ys = [p[1] for r in roads for p in r['points']]
    return min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin


def touched_tiles(bbox):
    """(row_range, col_range) and ordered list of (row, col, index) touched by bbox."""
    x0, x1, y0, y1 = bbox
    c0 = max(0, min(GRID_N - 1, math.floor((x0 + WORLD_HALF) / TILE_M)))
    c1 = max(0, min(GRID_N - 1, math.floor((x1 + WORLD_HALF) / TILE_M)))
    r0 = max(0, min(GRID_N - 1, math.floor((WORLD_HALF - y1) / TILE_M)))
    r1 = max(0, min(GRID_N - 1, math.floor((WORLD_HALF - y0) / TILE_M)))
    tiles = [(r, c, r * GRID_N + c) for r in range(r0, r1 + 1) for c in range(c0, c1 + 1)]
    return (r0, r1, c0, c1), tiles


def world_to_px(x, y, x0, y1, size_px):
    """Map world (x, y) to image pixel (px, py): top row = north (y1), left col = west (x0)."""
    scale = size_px / TILE_M
    return (x - x0) * scale, (y1 - y) * scale


def render_tile(town, row, col):
    """Render one 512 x 512 RGB uint8 numpy array for tile (row, col)."""
    size = TILE_PX * SS
    scale = size / TILE_M
    x0, x1, y0, y1 = tile_bounds(row, col)
    lane_w = town['lane_width']

    canvas = Image.new('RGB', (size, size), BG_COLOUR)
    draw = ImageDraw.Draw(canvas)

    # Sort roads so major carriageways sit cleanly over minor streets at joins
    roads = sorted(town['roads'], key=lambda r: DRAW_ORDER.get(r['kind'], 1))

    # 1. Asphalt polygons + round caps at every point so joins have no gaps
    for r in roads:
        n_lanes = r['lanes_along'] + r['lanes_against']
        if n_lanes <= 0 or len(r['points']) < 2:
            continue
        col_rgb = ROAD_COLOURS[r['kind']]
        hw = (lane_w * n_lanes + SHOULDER_M) * 0.5 * scale
        pts = [world_to_px(p[0], p[1], x0, y1, size) for p in r['points']]

        # Skip roads completely outside this tile + road half-width
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        if max(xs) + hw < 0 or min(xs) - hw > size or max(ys) + hw < 0 or min(ys) - hw > size:
            continue

        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            dx, dy = bx - ax, by - ay
            seg = math.hypot(dx, dy)
            if seg < 1e-6:
                continue
            rx, ry = dy / seg * hw, -dx / seg * hw
            poly = [(ax + rx, ay + ry), (bx + rx, by + ry), (bx - rx, by - ry), (ax - rx, ay - ry)]
            draw.polygon(poly, fill=col_rgb)
        for px, py in pts:
            draw.ellipse((px - hw, py - hw, px + hw, py + hw), fill=col_rgb)

    # 2. Thin white centre line on two-way roads
    line_w = max(1, SS)
    for r in roads:
        if not (r['lanes_along'] > 0 and r['lanes_against'] > 0) or len(r['points']) < 2:
            continue
        pts = [world_to_px(p[0], p[1], x0, y1, size) for p in r['points']]
        draw.line(pts, fill=CENTRE_COLOUR, width=line_w, joint='curve')

    # 3. Small red dot at junctions with traffic lights
    dot_r = LIGHT_RADIUS_M * scale
    for j in town['junctions']:
        if not j.get('lights'):
            continue
        px, py = world_to_px(j['x'], j['y'], x0, y1, size)
        if px + dot_r < 0 or px - dot_r > size or py + dot_r < 0 or py - dot_r > size:
            continue
        draw.ellipse((px - dot_r, py - dot_r, px + dot_r, py + dot_r), fill=LIGHT_COLOUR)

    img = canvas.resize((TILE_PX, TILE_PX), Image.Resampling.LANCZOS)
    return np.asarray(img, dtype=np.uint8)


def main(out_dir):
    with open(os.path.join(REPO, 'docs', 'town.json'), 'r', encoding='utf-8') as f:
        town = json.load(f)

    bbox = town_bbox(town['roads'])
    (r0, r1, c0, c1), tiles = touched_tiles(bbox)

    os.makedirs(out_dir, exist_ok=True)
    mosaic = Image.new('RGB', ((c1 - c0 + 1) * TILE_PX, (r1 - r0 + 1) * TILE_PX), BG_COLOUR)

    names = []
    for r, c, idx in tiles:
        name = f'radar{idx:02d}'
        arr = render_tile(town, r, c)
        with open(os.path.join(out_dir, f'{name}.txd'), 'wb') as f:
            f.write(txd(arr, name))
        mosaic.paste(Image.fromarray(arr), ((c - c0) * TILE_PX, (r - r0) * TILE_PX))
        names.append(name)

    preview_path = os.path.join(REPO, 'docs', 'town_radar_preview.png')
    os.makedirs(os.path.dirname(preview_path), exist_ok=True)
    mosaic.save(preview_path)

    x0, x1, y0, y1 = bbox
    print(f'bbox (+{MARGIN_M:.0f} m): x {x0:.1f}..{x1:.1f}, y {y0:.1f}..{y1:.1f}')
    print(f'tiles ({len(names)}): {", ".join(names)} -> {out_dir}')
    print(f'preview -> {preview_path}')


if __name__ == '__main__':
    game = os.environ.get('GTA_SA_DIR', DEFAULT_GAME)
    default_out = os.path.join(game, 'modloader', MOD_NAME)
    main(sys.argv[1] if len(sys.argv) > 1 else default_out)
