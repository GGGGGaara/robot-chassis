"""Choose observed positions from which the robot can look toward unknown space."""
from dataclasses import dataclass
from functools import lru_cache
import math


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    origin: tuple
    data: tuple

    @property
    def geometry(self):
        return self.width, self.height, self.resolution, self.origin

    def index(self, xy):
        return tuple(math.floor((coord-origin)/self.resolution) for coord,origin in zip(xy,self.origin))

    def center(self, x, y):
        return (self.origin[0]+(x+.5)*self.resolution,self.origin[1]+(y+.5)*self.resolution)

    def at(self, x, y):
        if 0 <= x < self.width and 0 <= y < self.height:
            return self.data[y*self.width+x]
        return None

    def value(self, xy):
        return self.at(*self.index(xy))

    def circle_offsets(self, radius):
        reach = math.ceil(radius/self.resolution+.5)
        return [(x,y) for x in range(-reach,reach+1) for y in range(-reach,reach+1)
                if math.hypot(max(0,abs(x)-.5),max(0,abs(y)-.5))*self.resolution <= radius]

    def observed_footprint(self, xy, radius):
        x,y = self.index(xy)
        return all(self.at(x+dx,y+dy)==0 for dx,dy in self.circle_offsets(radius))

    def observed_path(self, points):
        if not points or self.value(points[0])!=0:
            return False
        for a,b in zip(points,points[1:]):
            steps = max(1,math.ceil(math.dist(a,b)/(self.resolution*.4)))
            if steps>8192:
                return False
            for step in range(1,steps+1):
                weight=step/steps
                point=(a[0]+(b[0]-a[0])*weight,a[1]+(b[1]-a[1])*weight)
                if self.value(point)!=0:
                    return False
        return True


class ObservationHistory:
    """Remember discovery for ranking; only the live grid can authorize a path."""
    def __init__(self):
        self.geometry = None
        self.seen = bytearray()
        self.empty_attempts = 0
        self.last_footprint = set()

    def update(self, grid, robot_xy, footprint_radius, attempted=False):
        if self.geometry is None:
            self.geometry = grid.geometry
            self.seen = bytearray(len(grid.data))
        elif self.geometry != grid.geometry:
            raise ValueError('exploration_map_geometry_changed')
        x, y = grid.index(robot_xy)
        # Exclude both footprints so exposing the old start seed isn't counted as progress.
        underneath = {
            (y + dy) * grid.width + x + dx
            for dx, dy in grid.circle_offsets(footprint_radius)
            if 0 <= x + dx < grid.width and 0 <= y + dy < grid.height
        }
        discovered = 0
        for index, value in enumerate(grid.data):
            if value in (0, 100) and not self.seen[index] and index not in underneath:
                self.seen[index] = 1
                if index not in self.last_footprint:
                    discovered += 1
        self.last_footprint = underneath
        if discovered:
            self.empty_attempts = 0
        elif attempted:
            self.empty_attempts += 1
        return discovered


@lru_cache(maxsize=4096)
def ray_interior(dx, dy):
    """Cells touched before a sight ray's last cell, including corner neighbors."""
    nx, ny = abs(dx), abs(dy)
    step_x = 1 if dx > 0 else -1
    step_y = 1 if dy > 0 else -1
    crossed_x = crossed_y = x = y = 0
    cells = []
    while crossed_x < nx or crossed_y < ny:
        next_x = (1 + 2 * crossed_x) * ny
        next_y = (1 + 2 * crossed_y) * nx
        if next_x == next_y:
            cells.extend(((x + step_x, y), (x, y + step_y)))
            x += step_x
            y += step_y
            crossed_x += 1
            crossed_y += 1
        elif next_x < next_y:
            x += step_x
            crossed_x += 1
        else:
            y += step_y
            crossed_y += 1
        if (x, y) != (dx, dy):
            cells.append((x, y))
    return tuple(cells)


def observation_goals(grid, pose, target, footprint_radius, visited=(), limit=7, seen=None):
    """Return bounded waypoint proposals. Nav2 must also validate each path."""
    body = grid.circle_offsets(footprint_radius)
    search = math.ceil(1.8/grid.resolution)
    x0,y0 = grid.index(pose[:2])
    initial_distance = math.dist(pose[:2],target[:2])
    sight_rays = [(x, y, ray_interior(x, y)) for x, y in grid.circle_offsets(1.15)
                  if footprint_radius + .05 <= math.hypot(x, y) * grid.resolution <= 1.15]
    candidates = []
    for y in range(max(0,y0-search),min(grid.height,y0+search+1)):
        for x in range(max(0,x0-search),min(grid.width,x0+search+1)):
            if grid.at(x,y)!=0:
                continue
            point = grid.center(x,y)
            travel = math.dist(point,pose[:2])
            if not .32<=travel<=1.8 or any(math.dist(point,old[:2])<.30 for old in visited):
                continue
            if any(grid.at(x+dx,y+dy)!=0 for dx,dy in body):
                continue
            unknown = [(dx, dy) for dx, dy, ray in sight_rays
                       if grid.at(x + dx, y + dy) == -1
                       and all(grid.at(x + rx, y + ry) == 0 for rx, ry in ray)]
            if len(unknown)<4:
                continue
            # Select a viewing direction toward the unknown sector nearest
            # the final goal, rather than using the centroid of opposite sectors.
            def goal_distance(offset):
                return math.dist(grid.center(x+offset[0],y+offset[1]),target[:2])
            dx,dy = min(unknown,key=goal_distance)
            yaw = math.atan2(dy,dx)
            advancement = initial_distance-math.dist(point,target[:2])
            gain = sum(.35 if seen is not None and seen[(y + ay) * grid.width + x + ax] else 1.
                       for ax, ay in unknown if ax * dx + ay * dy > 0) * grid.resolution**2
            score = advancement + .8*min(gain,1.) - .22*travel
            candidates.append((score,[*point,yaw]))
    proposals = []
    for _,candidate in sorted(candidates,key=lambda item:item[0],reverse=True):
        if all(math.dist(candidate[:2],other[:2])>=.30 for other in proposals):
            proposals.append(candidate)
            if len(proposals)>=limit:
                break
    return proposals
