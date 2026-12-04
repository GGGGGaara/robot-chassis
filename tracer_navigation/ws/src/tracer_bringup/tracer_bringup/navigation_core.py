"""Pure task-2 target and arrival rules; no ROS or hardware access."""
import math
import re
import time


def vector(value, size):
    if not isinstance(value, (list, tuple)) or len(value) != size or any(
            type(v) not in (int, float) or not math.isfinite(v) for v in value):
        raise ValueError('Expected finite numeric vector of length ' + str(size))
    return list(map(float, value))


def angle_error(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def arrival(pose, goal, position_tolerance=.20, yaw_tolerance=.15):
    pose, goal = vector(pose, 3), vector(goal, 3)
    distance, angle = math.dist(pose[:2], goal[:2]), angle_error(pose[2], goal[2])
    return distance <= position_tolerance and angle <= yaw_tolerance, distance, angle


class GoalRegistry:
    def __init__(self, document, map_sha):
        if not re.fullmatch('[0-9a-f]{64}', map_sha):
            raise ValueError('Reference map SHA256 required')
        if document.get('frame_id') != 'map' or document.get('units') != 'm':
            raise ValueError('Destinations require map frame and metres')
        if document.get('map_sha256') != map_sha:
            raise ValueError('Destination reference map mismatch')
        self.map_sha = map_sha
        self.named = {}
        for name, pose in document.get('locations', {}).items():
            if not isinstance(name, str) or not name.strip() or any(ord(c)<32 for c in name) or name.startswith('coordinate:'):
                raise ValueError('Invalid registered name')
            self.named[name] = vector(pose, 3)
        self.temporary = {}

    def register(self, request, pose, now=None):
        now = time.monotonic() if now is None else now
        self.temporary = {k:v for k,v in self.temporary.items() if v['expires'] > now}
        if len(self.temporary) >= 32:
            raise ValueError('Coordinate registry full')
        pose = vector(pose, 3)
        if request.get('frame') != 'map' or request.get('units') != 'm' or request.get('map_sha256') != self.map_sha:
            raise ValueError('Coordinate frame/units/map mismatch')
        task_id = request.get('task_id', '')
        if not isinstance(task_id,str) or not re.fullmatch('[0-9a-f]{32}', task_id):
            raise ValueError('Coordinate task requires unique UUID hex')
        if ('goal' in request) == ('offset' in request):
            raise ValueError('Use goal or offset, not both')
        if 'offset' in request:
            x,y = vector(request['offset'], 2); c,s = math.cos(pose[2]),math.sin(pose[2])
            xy = [pose[0]+c*x-s*y, pose[1]+s*x+c*y]
        else:
            xy = vector(request['goal'], 2)
        if not .05 <= math.dist(pose[:2], xy) <= 15:
            raise ValueError('Coordinate displacement must be 0.05..15 metres')
        yaw = request.get('yaw_rad', math.atan2(xy[1]-pose[1], xy[0]-pose[0]))
        goal = vector([*xy,yaw], 3)
        name = 'coordinate:' + task_id
        if name in self.temporary:
            raise ValueError('Coordinate task UUID already registered')
        result = dict(name=name, task_id=task_id, start=pose, goal=goal, expires=now+120.)
        self.temporary[name] = result
        return {k:result[k] for k in ('name','task_id','start','goal')}

    def resolve(self, name, task_id, now=None):
        if name in self.named:
            return list(self.named[name])
        item = self.temporary.get(name)
        now = time.monotonic() if now is None else now
        if item is None or item['task_id'] != task_id or item['expires'] <= now:
            raise ValueError('unknown_target: ' + name)
        # Single-use registration; no later request can move this goal.
        del self.temporary[name]
        return list(item['goal'])
