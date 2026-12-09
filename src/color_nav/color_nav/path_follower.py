"""Pure-pursuit path following + arrival logic (no ROS imports)."""
import math

IDLE, NAVIGATING, ALIGNING, ARRIVED = 'IDLE', 'NAVIGATING', 'ALIGNING', 'ARRIVED'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


class PathFollower:

    def __init__(self, target_distance=0.45, resume_margin=0.25, max_linear=0.2,
                 max_angular=1.0, lookahead=0.3, obstacle_stop=0.17):
        self.target_distance = target_distance
        self.resume_margin = resume_margin
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.lookahead = lookahead
        self.obstacle_stop = obstacle_stop
        self.state = IDLE

    def _target_on_path(self, path, p):
        best = (math.inf, 0, 0.0)
        for i in range(len(path) - 1):
            ax, ay = path[i]
            bx, by = path[i + 1]
            abx, aby = bx - ax, by - ay
            l2 = abx * abx + aby * aby
            t = 0.0 if l2 == 0 else _clamp(((p[0] - ax) * abx + (p[1] - ay) * aby) / l2, 0, 1)
            d = math.hypot(ax + t * abx - p[0], ay + t * aby - p[1])
            if d < best[0]:
                best = (d, i, t)
        _, i, t = best
        remaining = self.lookahead
        ax, ay = path[i]
        bx, by = path[i + 1]
        cx, cy = ax + t * (bx - ax), ay + t * (by - ay)
        while True:
            seg = math.hypot(bx - cx, by - cy)
            if seg >= remaining or i >= len(path) - 2:
                f = 1.0 if seg == 0 else min(1.0, remaining / seg)
                return cx + f * (bx - cx), cy + f * (by - cy)
            remaining -= seg
            i += 1
            cx, cy = bx, by
            bx, by = path[i + 1]

    def update(self, pose, ball, path, front_range=math.inf):
        """pose=(x, y, yaw), ball=(x, y) or None, path=list of (x, y) or None."""
        if ball is None:
            self.state = IDLE
            return 0.0, 0.0
        x, y, yaw = pose
        dist = math.hypot(ball[0] - x, ball[1] - y)
        herr = wrap(math.atan2(ball[1] - y, ball[0] - x) - yaw)

        if self.state in (IDLE, ARRIVED, ALIGNING):
            if dist > self.target_distance + (self.resume_margin if self.state != IDLE else 0.0):
                self.state = NAVIGATING
        if self.state == NAVIGATING and dist <= self.target_distance:
            self.state = ALIGNING
        if self.state == IDLE:
            self.state = NAVIGATING

        if self.state == ALIGNING:
            if abs(herr) < 0.1:
                self.state = ARRIVED
                return 0.0, 0.0
            return 0.0, _clamp(2.0 * herr, -self.max_angular, self.max_angular)
        if self.state == ARRIVED:
            return 0.0, 0.0

        if not path or len(path) < 2:
            return 0.0, 0.0                       # no path (yet): wait
        tx, ty = self._target_on_path(path, (x, y))
        e = wrap(math.atan2(ty - y, tx - x) - yaw)
        ang = _clamp(2.0 * e, -self.max_angular, self.max_angular)
        lin = self.max_linear * max(0.0, 1.0 - abs(e) / 1.0)
        lin = min(lin, max(0.05, 0.6 * (dist - self.target_distance)))
        if front_range < self.obstacle_stop:
            lin = 0.0
        return lin, ang
