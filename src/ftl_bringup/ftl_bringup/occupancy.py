"""Minimal reader for nav2 map_server maps (YAML + PGM) and a tiny PNG writer.

No ROS or third-party imaging dependency, so it runs anywhere (including on
Windows) and is unit tested.
"""

import math
import os
import struct
import zlib

import yaml

FREE, OCCUPIED, UNKNOWN = 0, 1, 2


def _read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0

    def next_token():
        nonlocal pos
        while True:
            while pos < len(data) and data[pos:pos + 1].isspace():
                pos += 1
            if data[pos:pos + 1] == b'#':
                while pos < len(data) and data[pos:pos + 1] not in (b'\n', b'\r'):
                    pos += 1
                continue
            break
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        return data[start:pos]

    magic = next_token()
    if magic not in (b'P5', b'P2'):
        raise ValueError(f'{path}: only PGM (P5/P2) maps are supported, got {magic!r}')
    width, height, maxval = int(next_token()), int(next_token()), int(next_token())
    if magic == b'P5':
        if maxval > 255:
            raise ValueError(f'{path}: 16-bit PGM not supported')
        pos += 1  # single whitespace after maxval
        pixels = list(data[pos:pos + width * height])
    else:
        pixels = [int(next_token()) for _ in range(width * height)]
    if len(pixels) != width * height:
        raise ValueError(f'{path}: truncated image')
    if maxval != 255:
        pixels = [round(p * 255 / maxval) for p in pixels]
    return width, height, pixels


class OccupancyMap:
    """Trinary occupancy grid as map_server interprets it."""

    def __init__(self, yaml_path):
        with open(yaml_path, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        image = meta['image']
        if not os.path.isabs(image):
            image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
        self.image_path = image
        self.resolution = float(meta['resolution'])
        origin = meta.get('origin', [0.0, 0.0, 0.0])
        self.origin_x, self.origin_y = float(origin[0]), float(origin[1])
        self.origin_yaw = float(origin[2]) if len(origin) > 2 else 0.0
        if abs(self.origin_yaw) > 1e-6:
            raise ValueError('maps with a rotated origin are not supported')
        negate = int(meta.get('negate', 0))
        occ_th = float(meta.get('occupied_thresh', 0.65))
        free_th = float(meta.get('free_thresh', 0.25))
        self.width, self.height, pixels = _read_pgm(image)
        self.pixels = pixels
        self.cells = []
        for v in pixels:
            p = v / 255.0 if negate else (255 - v) / 255.0
            self.cells.append(OCCUPIED if p > occ_th else FREE if p < free_th else UNKNOWN)

    def world_to_cell(self, x, y):
        """Map-frame metres -> (col, row) with row 0 at the top of the image."""
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row_from_bottom = int(math.floor((y - self.origin_y) / self.resolution))
        return col, self.height - 1 - row_from_bottom

    def cell(self, col, row):
        if 0 <= col < self.width and 0 <= row < self.height:
            return self.cells[row * self.width + col]
        return UNKNOWN

    def clearance_problem(self, x, y, radius):
        """None if a disc of ``radius`` around (x, y) is all free, else a reason."""
        c0, r0 = self.world_to_cell(x, y)
        n = int(math.ceil(radius / self.resolution))
        unknown = False
        for dr in range(-n, n + 1):
            for dc in range(-n, n + 1):
                if (dr * dr + dc * dc) * self.resolution ** 2 > radius ** 2:
                    continue
                state = self.cell(c0 + dc, r0 + dr)
                if state == OCCUPIED:
                    return 'obstacle within clearance radius'
                if state == UNKNOWN:
                    unknown = True
        if unknown:
            return 'unknown (unmapped) cells within clearance radius'
        return None

    def bounds(self):
        return (self.origin_x, self.origin_y,
                self.origin_x + self.width * self.resolution,
                self.origin_y + self.height * self.resolution)


def write_png(path, width, height, rgb_rows):
    """Write an 8-bit RGB PNG. ``rgb_rows`` is a list of bytearrays (3*width each)."""
    raw = b''.join(b'\x00' + bytes(row) for row in rgb_rows)

    def chunk(tag, body):
        return (struct.pack('>I', len(body)) + tag + body
                + struct.pack('>I', zlib.crc32(tag + body) & 0xffffffff))

    png = (b'\x89PNG\r\n\x1a\n'
           + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
           + chunk(b'IDAT', zlib.compress(raw, 9))
           + chunk(b'IEND', b''))
    with open(path, 'wb') as f:
        f.write(png)


def render_route_png(omap, poses_map, ok_flags, path, scale=4, start=(0.0, 0.0)):
    """Draw the map with the start (blue) and waypoints (green ok / red bad)."""
    w, h = omap.width * scale, omap.height * scale
    rows = []
    for r in range(omap.height):
        row = bytearray()
        for c in range(omap.width):
            state = omap.cells[r * omap.width + c]
            color = (255, 255, 255) if state == FREE else (40, 40, 40) if state == OCCUPIED \
                else (190, 190, 190)
            row.extend(bytes(color) * scale)
        for _ in range(scale):
            rows.append(bytearray(row))

    def dot(x, y, color, radius_px):
        c, r = omap.world_to_cell(x, y)
        cx, cy = c * scale + scale // 2, r * scale + scale // 2
        for yy in range(cy - radius_px, cy + radius_px + 1):
            for xx in range(cx - radius_px, cx + radius_px + 1):
                if 0 <= xx < w and 0 <= yy < h and \
                        (xx - cx) ** 2 + (yy - cy) ** 2 <= radius_px ** 2:
                    rows[yy][3 * xx:3 * xx + 3] = bytes(color)

    prev = start
    for (x, y, _), ok in zip(poses_map, ok_flags):
        steps = max(1, int(math.hypot(x - prev[0], y - prev[1]) / (omap.resolution / 2)))
        for i in range(steps + 1):
            t = i / steps
            dot(prev[0] + t * (x - prev[0]), prev[1] + t * (y - prev[1]), (120, 160, 230), 1)
        prev = (x, y)
    dot(start[0], start[1], (30, 80, 220), 3 * scale // 2 + 2)
    for (x, y, _), ok in zip(poses_map, ok_flags):
        dot(x, y, (40, 170, 70) if ok else (220, 40, 40), 3 * scale // 2 + 2)
    write_png(path, w, h, rows)
