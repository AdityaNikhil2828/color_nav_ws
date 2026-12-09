"""Overhead-camera geometry, costmap building and A* planning (no ROS imports)."""
import heapq
import math

import cv2
import numpy as np


class OverheadCamera:
    """Fixed camera looking straight down. Image up = world +x, image left = world +y
    (this matches a Gazebo camera posed 'x y z 0 1.5708 0')."""

    def __init__(self, x=0.0, y=0.0, z=9.0, hfov=1.0, width=800, height=800):
        self.x, self.y, self.z = x, y, z
        self.width, self.height = width, height
        self.focal = (width / 2.0) / math.tan(hfov / 2.0)   # pixels

    def world_to_pixel(self, wx, wy, wz=0.0):
        depth = self.z - wz
        u = self.width / 2.0 - self.focal * (wy - self.y) / depth
        v = self.height / 2.0 - self.focal * (wx - self.x) / depth
        return u, v

    def pixel_to_world(self, u, v, wz=0.0):
        depth = self.z - wz
        wy = self.y - (u - self.width / 2.0) * depth / self.focal
        wx = self.x - (v - self.height / 2.0) * depth / self.focal
        return wx, wy

    def metres_to_px(self, metres, wz=0.0):
        return metres * self.focal / (self.z - wz)


class Costmap:
    def __init__(self, x_min, y_min, res, blocked, penalty, inflated_px):
        self.x_min, self.y_min, self.res = x_min, y_min, res
        self.blocked = blocked            # bool [ix, iy]
        self.penalty = penalty            # extra cost multiplier [ix, iy]
        self.inflated_px = inflated_px    # uint8 image-space mask (for debug overlay)
        nx, ny = blocked.shape
        xs = x_min + (np.arange(nx) + 0.5) * res
        ys = y_min + (np.arange(ny) + 0.5) * res
        self.X, self.Y = np.meshgrid(xs, ys, indexing='ij')

    def to_cell(self, x, y):
        return (int(math.floor((x - self.x_min) / self.res)),
                int(math.floor((y - self.y_min) / self.res)))

    def to_world(self, ix, iy):
        return (self.x_min + (ix + 0.5) * self.res,
                self.y_min + (iy + 0.5) * self.res)

    def in_bounds(self, ix, iy):
        return 0 <= ix < self.blocked.shape[0] and 0 <= iy < self.blocked.shape[1]


def build_costmap(frame_bgr, cam, robot_xy, red_mask=None, extent=3.5, res=0.05,
                  inflation=0.31, floor_tol=28, robot_erase=0.30,
                  start_free=0.35, hard_radius=0.12):
    """Obstacles = every pixel that differs from the dominant floor colour."""
    floor = np.median(frame_bgr.reshape(-1, 3), axis=0)
    diff = np.abs(frame_bgr.astype(np.int16) - floor.astype(np.int16)).max(axis=2)
    obst = ((diff > floor_tol) * 255).astype(np.uint8)

    if red_mask is not None:       # the ball is the goal, not an obstacle
        obst[cv2.dilate(red_mask, np.ones((7, 7), np.uint8)) > 0] = 0
    ru, rv = cam.world_to_pixel(robot_xy[0], robot_xy[1], 0.1)
    cv2.circle(obst, (int(ru), int(rv)), int(cam.metres_to_px(robot_erase, 0.1)), 0, -1)

    def dilate(mask, metres):
        r = max(1, int(cam.metres_to_px(metres)))
        return cv2.dilate(mask, cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))

    inflated = dilate(obst, inflation)
    hard = dilate(obst, hard_radius)

    n = int(round(2 * extent / res))
    x_min = y_min = -extent
    xs = x_min + (np.arange(n) + 0.5) * res
    X, Y = np.meshgrid(xs, xs, indexing='ij')
    u, v = cam.world_to_pixel(X, Y)
    inside = (u >= 0) & (u < cam.width) & (v >= 0) & (v < cam.height)
    ui = np.clip(np.round(u).astype(int), 0, cam.width - 1)
    vi = np.clip(np.round(v).astype(int), 0, cam.height - 1)
    blocked = (inflated[vi, ui] > 0) | ~inside
    hard_b = (hard[vi, ui] > 0) | ~inside
    # The robot is physically here, so its surroundings are free -- but never
    # re-open cells that are (nearly) touching a real obstacle.
    near_robot = np.hypot(X - robot_xy[0], Y - robot_xy[1]) <= start_free
    blocked = (blocked & ~near_robot) | hard_b

    free_u8 = (~blocked).astype(np.uint8) * 255
    clearance = cv2.distanceTransform(free_u8, cv2.DIST_L2, 5) * res
    penalty = 4.0 * np.clip(0.5 - clearance, 0.0, None) / 0.5
    return Costmap(x_min, y_min, res, blocked, penalty, inflated)


_NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def _astar(cm, start, ball, goal_radius):
    nx, ny = cm.blocked.shape
    blocked = cm.blocked.ravel().tolist()
    pen = cm.penalty.ravel().tolist()
    dball = np.hypot(cm.X - ball[0], cm.Y - ball[1]).ravel().tolist()
    s = start[0] * ny + start[1]
    inf = float('inf')
    g = [inf] * (nx * ny)
    parent = [-1] * (nx * ny)
    g[s] = 0.0
    heap = [(max(0.0, dball[s] - goal_radius), s)]
    res = cm.res
    while heap:
        _, cur = heapq.heappop(heap)
        if dball[cur] <= goal_radius and not blocked[cur]:
            path = []
            while cur != -1:
                path.append((cur // ny, cur % ny))
                cur = parent[cur]
            return path[::-1]
        cx, cy = divmod(cur, ny)
        for dx, dy in _NEIGHBOURS:
            x, y = cx + dx, cy + dy
            if not (0 <= x < nx and 0 <= y < ny):
                continue
            n = x * ny + y
            if blocked[n]:
                continue
            if dx and dy and (blocked[(cx + dx) * ny + cy] or blocked[cx * ny + cy + dy]):
                continue       # no corner cutting
            step = res * (1.41421356 if dx and dy else 1.0) * (1.0 + pen[n])
            ng = g[cur] + step
            if ng < g[n]:
                g[n] = ng
                parent[n] = cur
                heapq.heappush(heap, (ng + max(0.0, dball[n] - goal_radius), n))
    return None


def _line_free(cm, a, b):
    dist = math.hypot(b[0] - a[0], b[1] - a[1])
    steps = max(1, int(dist / (cm.res * 0.5)))
    for i in range(steps + 1):
        t = i / steps
        ix, iy = cm.to_cell(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        if not cm.in_bounds(ix, iy) or cm.blocked[ix, iy]:
            return False
    return True


def plan_path(cm, start_xy, ball_xy, goal_radii=(0.45, 0.7, 1.0)):
    """World-frame waypoints from start to somewhere within goal_radius of the ball."""
    sx, sy = cm.to_cell(*start_xy)
    if not cm.in_bounds(sx, sy):
        return None
    for radius in goal_radii:
        cells = _astar(cm, (sx, sy), ball_xy, radius)
        if cells:
            pts = [cm.to_world(ix, iy) for ix, iy in cells]
            pts[0] = tuple(start_xy)
            out, i = [pts[0]], 0          # string-pulling: drop needless waypoints
            while i < len(pts) - 1:
                j = len(pts) - 1
                while j > i + 1 and not _line_free(cm, pts[i], pts[j]):
                    j -= 1
                out.append(pts[j])
                i = j
            return out
    return None
