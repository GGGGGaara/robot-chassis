"""Fixed coordinates for one survey of a new site, with no saved reference."""
import json
import math
import os
from pathlib import Path
import secrets

import numpy as np


def directory():
    value = os.environ.get('TRACER_LIVE_SESSION_DIR')
    return Path(value) if value else None


def create(directory, resolution):
    size = 2 * int(round(16 / resolution))
    metadata = {'width': size, 'height': size, 'resolution': resolution,
                'origin': [-size * resolution / 2] * 2,
                'sha256': secrets.token_hex(32), 'fixed_map': False,
                'mount_preview':bool(os.environ.get('TRACER_LIVE_PREVIEW_MOUNT'))}
    with (directory / 'map_source.json').open('x', encoding='utf-8') as stream:
        json.dump(metadata, stream)
    return metadata


def load(directory):
    return json.loads((directory / 'map_source.json').read_text(encoding='utf-8'))


def planning_grid(metadata, live, origin):
    """Embed the current scan grid without turning missing evidence into free cells."""
    grid = np.full((metadata['height'], metadata['width']), -1, dtype=np.int8)
    offset = np.rint((np.asarray(origin) - metadata['origin']) / metadata['resolution']).astype(int)
    x, y = offset
    h, w = live.shape
    xmin, xmax = max(0, x), min(grid.shape[1], x + w)
    ymin, ymax = max(0, y), min(grid.shape[0], y + h)
    if xmin < xmax and ymin < ymax:
        grid[ymin:ymax, xmin:xmax] = live[ymin-y:ymax-y, xmin-x:xmax-x]
    return grid


def seed_occupied_footprint(grid, origin, resolution, pose, length, width):
    """Let the planner start inside the body without supplying outside clearance."""
    x, y, yaw = pose
    extent = math.hypot(length, width) / 2
    xy_origin = np.asarray(origin)
    low = np.maximum(0, np.floor((np.asarray([x, y])-extent-xy_origin)/resolution).astype(int))
    high = np.minimum(grid.shape[::-1], np.ceil((np.asarray([x, y])+extent-xy_origin)/resolution).astype(int))
    if np.any(high <= low):
        return
    yy, xx = np.mgrid[low[1]:high[1], low[0]:high[0]]
    dx = xy_origin[0] + (xx + .5)*resolution - x
    dy = xy_origin[1] + (yy + .5)*resolution - y
    c, s = math.cos(yaw), math.sin(yaw)
    # The projection of a whole grid square, including its corners, must fit.
    half_projection = resolution / 2 * (abs(c) + abs(s))
    inside = ((abs(c*dx + s*dy)+half_projection <= length/2) &
              (abs(-s*dx + c*dy)+half_projection <= width/2))
    unknown_inside = inside & (grid[yy, xx] < 0)
    grid[yy[unknown_inside], xx[unknown_inside]] = 0
