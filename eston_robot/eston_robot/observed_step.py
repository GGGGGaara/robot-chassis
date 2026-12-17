"""Check new swept space for short steps using the live occupancy grid."""
import math

import numpy as np

from .base import integrate_pose


def clearance(grid, origin, resolution, start, poses, *, half_length=.405, half_width=.2725, padding=.05):
    """Return observed/unknown/occupied cell counts for a sampled footprint sweep."""
    if not poses or not 0 < resolution <= .20:
        raise ValueError("a sweep and a valid grid resolution are required")
    height, width = grid.shape
    # Cell projection plus a half sample gap bounds the between-pose footprint.
    cell_pad = resolution / math.sqrt(2)
    body_radius = math.hypot(half_length + padding, half_width + padding)
    gap_pad = .5 * max((math.dist(a[:2], b[:2]) +
                       body_radius * abs(math.remainder(b[2]-a[2], 2*math.pi))
                       for a, b in zip(poses, poses[1:])), default=0.)
    along = half_length + padding + cell_pad + gap_pad
    across = half_width + padding + cell_pad + gap_pad
    radius = math.hypot(along, across)
    columns = np.arange(math.floor((min(p[0] for p in poses)-radius-origin[0])/resolution),
                        math.floor((max(p[0] for p in poses)+radius-origin[0])/resolution)+1)
    rows = np.arange(math.floor((min(p[1] for p in poses)-radius-origin[1])/resolution),
                     math.floor((max(p[1] for p in poses)+radius-origin[1])/resolution)+1)
    x = origin[0] + (columns[None, :] + .5) * resolution
    y = origin[1] + (rows[:, None] + .5) * resolution
    swept = np.zeros((len(rows), len(columns)), dtype=bool)
    body_sweep = np.zeros_like(swept)
    def body_coordinates(pose):
        dx, dy = x-pose[0], y-pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return np.abs(c*dx+s*dy), np.abs(-s*dx+c*dy)

    for pose in poses:
        u, v = body_coordinates(pose)
        swept |= (u <= along) & (v <= across)
        body_sweep |= (u <= along-padding) & (v <= across-padding)
    u, v = body_coordinates(start)
    already_covered = (u + cell_pad <= half_length) & (v + cell_pad <= half_width)
    initial_padding = (u + cell_pad <= half_length + padding) & (v + cell_pad <= half_width + padding)
    in_bounds = ((rows[:, None] >= 0) & (rows[:, None] < height)
                 & (columns[None, :] >= 0) & (columns[None, :] < width))
    values = grid[np.clip(rows, 0, height-1)[:, None], np.clip(columns, 0, width-1)[None, :]]
    occupied = swept & in_bounds & (values > 0)
    # A fixed margin that is never touched by the moving body is not newly swept.
    unseen = ~in_bounds | (values < 0)
    required = (body_sweep & ~already_covered) | (swept & ~initial_padding)
    unknown = required & unseen
    known = swept & in_bounds & (values == 0)
    # A whole 5 cm cell can touch both the parked footprint and an unobserved
    # side. Refine only ambiguous unknown cells, with a conservative subcell bound.
    uncertain_y, uncertain_x = np.where(unknown)
    unknown_body = unknown_count = 0
    if len(uncertain_x) and any(pose != start for pose in poses):
        subcell = resolution / 5
        offset = (np.arange(5) - 2) * subcell
        dx, dy = np.meshgrid(offset, offset)
        px = x[0, uncertain_x, None] + dx.ravel()
        py = y[uncertain_y, 0, None] + dy.ravel()
        subpad = subcell / math.sqrt(2)
        def sub_coordinates(pose):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            u, v = px-pose[0], py-pose[1]
            return np.abs(c*u+s*v), np.abs(-s*u+c*v)
        u, v = sub_coordinates(start)
        initially_body = (u+subpad <= half_length) & (v+subpad <= half_width)
        initially_margin = ((u+subpad <= half_length+padding) &
                            (v+subpad <= half_width+padding))
        touched_body = np.zeros_like(initially_body)
        touched_margin = np.zeros_like(initially_margin)
        bound = subpad + gap_pad
        for pose in poses:
            u,v = sub_coordinates(pose)
            touched_body |= (u <= half_length+bound) & (v <= half_width+bound)
            touched_margin |= (u <= half_length+padding+bound) & (v <= half_width+padding+bound)
        new_body = touched_body & ~initially_body
        new_margin = touched_margin & ~initially_margin
        unknown_body = int(new_body.any(axis=1).sum())
        unknown_count = int((new_body | new_margin).any(axis=1).sum())
    return dict(known=int(known.sum()), unknown=unknown_count, occupied=int(occupied.sum()),
                unknown_body=unknown_body)

def proposals(grid, origin, resolution, start, target):
    """Score short forward paths that reduce distance to the frozen target."""
    x, y, yaw = start
    distance_to_goal = math.dist((x, y), target[:2])
    results = []
    for angle in (0., -.15, .15, -.30, .30):
        for distance in (.4, .30, .20, .12):
            count = max(2, math.ceil(distance / .02))
            path = [start]
            for i in range(1, count+1):
                t = i/count
                heading = yaw + angle*t
                if angle:
                    radius = distance/angle
                    px = x + radius*(math.sin(heading)-math.sin(yaw))
                    py = y + radius*(math.cos(yaw)-math.cos(heading))
                else:
                    px, py = x + distance*t*math.cos(yaw), y + distance*t*math.sin(yaw)
                path.append((px, py, heading))
            progress = distance_to_goal - math.dist(path[-1][:2], target[:2])
            if progress <= .02:
                continue
            evidence = clearance(grid, origin, resolution, start, path)
            results.append(dict(goal=path[-1], travel_m=distance, turn_rad=angle,
                                progress_m=progress, **evidence))
    return sorted(results, key=lambda item: (bool(item["occupied"]), bool(item["unknown"]),
                                             item["unknown"], -item["progress_m"]))

def mark_observed(grid, origin, resolution, scans, center, *, radius=1.2, contiguous_only=False):
    """Fill nearby unknown cells only when a contiguous measured fan covers all corners."""
    observed = grid.copy()
    height, width = grid.shape
    cx = math.floor((center[0]-origin[0])/resolution)
    cy = math.floor((center[1]-origin[1])/resolution)
    span = math.ceil(radius/resolution)
    angles_limit = math.radians(1.) + 1e-6
    for sensor, bearings, ranges in scans:
        valid = np.isfinite(ranges) & (ranges >= .05) & (ranges <= 20.)
        angles = np.asarray(bearings)[valid]
        distances = np.asarray(ranges)[valid]
        if len(angles) < 2:
            continue
        origin_row, origin_col = max(0,cy-span), max(0,cx-span)
        view = observed[origin_row:min(height,cy+span+1), origin_col:min(width,cx+span+1)]
        rows, columns = np.where(view == -1)
        x = origin[0]+(columns+origin_col)*resolution
        y = origin[1]+(rows+origin_row)*resolution
        dx = x[:,None] + np.array([0., resolution, 0., resolution]) - sensor[0]
        dy = y[:,None] + np.array([0., 0., resolution, resolution]) - sensor[1]
        rad = np.hypot(dx, dy)
        angle = (np.arctan2(dy, dx)-sensor[2]+math.pi) % (2*math.pi)-math.pi
        lo = np.searchsorted(angles, angle.min(axis=1), side="right") - 1
        hi = np.searchsorted(angles, angle.max(axis=1), side="left")
        cover = (rad.min(axis=1) >= .10) & (lo >= 0) & (hi < len(angles)) & (hi > lo)
        needed = rad.max(axis=1) + .10
        gap_limit = angles_limit
        if contiguous_only:
            samples = np.diff(bearings)
            if not np.all(np.isfinite(samples) & (samples > 0)):
                continue
            gap_limit = min(gap_limit, float(np.min(samples)) * 1.1)
        discontinuity = np.r_[0, np.cumsum(np.diff(angles) > gap_limit)]
        for index in np.flatnonzero(cover):
            first, last = lo[index], hi[index]
            if discontinuity[first] == discontinuity[last] and distances[first:last+1].min() >= needed[index]:
                view[rows[index], columns[index]] = 0
    return observed

def command_clearance(grid, origin, resolution, pose, command, *, horizon=1.2):
    """Validate the footprint as the current command is held over a short horizon."""
    poses = [pose]
    for _ in range(12):
        poses.append(integrate_pose(poses[-1], command, horizon / 12))
    return clearance(grid, origin, resolution, pose, poses)


def straight_new_clearance(grid, origin, resolution, pose, distance, *,
                           half_length=.405, half_width=.2725, padding=.05,
                           diagnostics=None):
    """Count newly entered cells for pure forward motion, including its front margin."""
    if not 0 < distance <= .5 or not 0 < resolution <= .20:
        raise ValueError("a short forward shift and valid resolution are required")
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    height, width = grid.shape
    center = resolution / 2
    limit = math.hypot(half_length+padding+distance, half_width+padding) + resolution
    columns = np.arange(math.floor((x-limit-origin[0])/resolution),
                        math.floor((x+limit-origin[0])/resolution)+1)
    rows = np.arange(math.floor((y-limit-origin[1])/resolution),
                     math.floor((y+limit-origin[1])/resolution)+1)
    wx = origin[0] + (columns[None, :]+.5)*resolution
    wy = origin[1] + (rows[:, None]+.5)*resolution
    in_bounds = ((rows[:, None] >= 0) & (rows[:, None] < height)
                 & (columns[None, :] >= 0) & (columns[None, :] < width))
    values = grid[np.clip(rows,0,height-1)[:,None],np.clip(columns,0,width-1)[None,:]]

    def rectangle(begin, end, lateral):
        midpoint = (begin+end)/2
        dx, dy = wx-(x+c*midpoint), wy-(y+s*midpoint)
        half = (end-begin)/2
        projection = center * (abs(c)+abs(s))
        # Separating axes of the oriented strip and the axis-aligned cell.
        return ((np.abs(c*dx+s*dy) < half + projection)
                & (np.abs(-s*dx+c*dy) < lateral + projection)
                & (np.abs(dx) < abs(c)*half + abs(s)*lateral + center)
                & (np.abs(dy) < abs(s)*half + abs(c)*lateral + center))

    body = rectangle(half_length, half_length+distance, half_width)
    front = rectangle(half_length+padding, half_length+padding+distance, half_width+padding)
    swept = rectangle(-half_length-padding, half_length+padding+distance, half_width+padding)
    unknown = (body | front) & (~in_bounds | (values < 0))
    occupied = swept & in_bounds & (values > 0)
    if diagnostics is not None:
        for category, mask in (("unknown", unknown), ("occupied", occupied)):
            cells = []
            for row, col in zip(*np.where(mask)):
                dx, dy = float(wx[0, col] - x), float(wy[row, 0] - y)
                cells.append({"map_xy": [round(x + dx, 4), round(y + dy, 4)],
                              "base_xy": [round(c*dx + s*dy, 4), round(-s*dx + c*dy, 4)],
                              "body": bool(body[row, col]),
                              "front_margin": bool(front[row, col])})
            diagnostics[category] = cells[:24]
    return dict(unknown=int(unknown.sum()), occupied=int(occupied.sum()))

def fine_forward_grid(grid, origin, resolution, fans, center):
    """Refine local ray coverage on a grid aligned to the coarse map."""
    if not fans:
        return None
    col, row = (math.floor((v-start)/resolution) for v, start in zip(center, origin))
    radius = math.ceil(.80 / resolution)
    x0, y0 = max(0, col-radius), max(0, row-radius)
    x1, y1 = min(grid.shape[1], col+radius+1), min(grid.shape[0], row+radius+1)
    if x0 >= x1 or y0 >= y1:
        return None
    base = grid[y0:y1, x0:x1]
    fine = np.repeat(np.repeat(base, 5, axis=0), 5, axis=1)
    corner = (origin[0]+x0*resolution, origin[1]+y0*resolution)
    step = resolution/5
    covered = mark_observed(fine, corner, step, fans, center, radius=.80, contiguous_only=True)
    return covered, corner, step


def nearly_straight(raw_yaw, recent_rates):
    """Tolerate a small isolated encoder fluctuation, and reject sustained rotation."""
    if abs(raw_yaw) > .04:
        return False
    return abs(raw_yaw if len(recent_rates) < 3 else float(np.median(recent_rates))) <= .015
