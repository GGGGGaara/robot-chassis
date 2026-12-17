"""Conservative projection of a growing SLAM grid onto a fixed session window."""
import math

import numpy as np


def project_cells(values, origin, resolution, *, side=480, window_origin=None):
    """Keep occupied cells, and mark free only when all overlapping source cells are free."""
    if window_origin is None:
        window_origin = (-side * resolution / 2,) * 2
    interval = np.arange(side + 1) * resolution
    x_edges, y_edges = (interval + window_origin[0], interval + window_origin[1])
    epsilon = resolution * 1e-7
    x_start = np.floor((x_edges[:-1] + epsilon - origin[0]) / resolution).astype(int)
    x_end = np.floor((x_edges[1:] - epsilon - origin[0]) / resolution).astype(int)
    y_start = np.floor((y_edges[:-1] + epsilon - origin[1]) / resolution).astype(int)
    y_end = np.floor((y_edges[1:] - epsilon - origin[1]) / resolution).astype(int)
    height, width = values.shape
    free = np.ones((side, side), dtype=bool)
    occupied = np.zeros_like(free)
    for y in (y_start, y_end):
        for x in (x_start, x_end):
            present = ((y[:, None] >= 0) & (y[:, None] < height)
                       & (x[None, :] >= 0) & (x[None, :] < width))
            cells = values[np.clip(y, 0, height - 1)[:, None], np.clip(x, 0, width - 1)[None, :]]
            free &= present & (cells == 0)
            occupied |= present & (cells > 0)
    return np.where(occupied, 100, np.where(free, 0, -1)).astype(np.int8)

class BeamHistory:
    """Short history of time-aligned scans; never retain across a map correction."""
    def __init__(self, max_age=.42):
        self.max_age = max_age
        self.frames = {}
        self.alignment = None

    def set_alignment(self, alignment):
        if self.alignment is None:
            self.alignment = alignment
        else:
            dx = alignment[0] - self.alignment[0]
            dy = alignment[1] - self.alignment[1]
            da = math.remainder(alignment[2] - self.alignment[2], 2*math.pi)
            if math.hypot(dx, dy) >= .035 or abs(da) >= .035:
                self.frames.clear()
                self.alignment = alignment

    def add(self, key, stamp, fan):
        frames = self.frames.setdefault(key, [])
        if not frames or stamp > frames[-1][0]:
            frames.append((stamp, fan))
            del frames[:-3]

    def current(self, now):
        active = {key: [(stamp, fan) for stamp, fan in frames if 0 <= now-stamp <= self.max_age]
                  for key, frames in self.frames.items()}
        self.frames = active
        if any(not active.get(key) or now-active[key][-1][0] >= .25
               for key in ("laser_front", "laser_rear")):
            return []
        return [fan for frames in active.values() for _,fan in frames]


def overlay_hits(grid, origin, resolution, fans):
    """Overlay recent endpoints in place without clearing unknown or SLAM obstacles."""
    # All recent endpoints take priority over supported free rays.
    for (x0,y0,heading), bearings, distances in fans:
        hits = np.isfinite(distances) & (distances >= .05) & (distances <= 4.)
        angles = bearings[hits] + heading
        x = np.floor((x0 + distances[hits]*np.cos(angles)-origin[0])/resolution).astype(int)
        y = np.floor((y0 + distances[hits]*np.sin(angles)-origin[1])/resolution).astype(int)
        inside = (0 <= x) & (x < grid.shape[1]) & (0 <= y) & (y < grid.shape[0])
        grid[y[inside],x[inside]] = 100
