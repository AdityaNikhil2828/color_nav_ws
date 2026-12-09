"""Closed loop: synthetic overhead image -> detector -> costmap -> A* -> follower -> robot."""
import math
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from color_nav.ball_detector import detect_red_ball                       # noqa: E402
from color_nav.overhead_map import OverheadCamera, build_costmap, plan_path  # noqa: E402
from color_nav.path_follower import PathFollower, ARRIVED                 # noqa: E402

CAM = OverheadCamera(0, 0, 9.0, 1.0, 800, 800)
PILLAR_R, ROBOT_R, WALL = 0.15, 0.20, 2.5


def render(robot, ball, pillars):
    img = np.full((800, 800, 3), 190, np.uint8)
    def px(p, z=0.0):
        u, v = CAM.world_to_pixel(p[0], p[1], z)
        return int(round(u)), int(round(v))
    # arena walls (black ring) and green outer blocks
    for a, b in (((-WALL, -WALL), (WALL, -WALL)), ((-WALL, WALL), (WALL, WALL)),
                 ((-WALL, -WALL), (-WALL, WALL)), ((WALL, -WALL), (WALL, WALL))):
        cv2.line(img, px(a), px(b), (20, 20, 20), int(CAM.metres_to_px(0.12)))
    for p in pillars:
        cv2.circle(img, px(p), int(CAM.metres_to_px(PILLAR_R)), (255, 255, 255), -1)
    cv2.circle(img, px(robot), int(CAM.metres_to_px(ROBOT_R, 0.1)), (40, 40, 40), -1)
    if ball is not None:
        cv2.circle(img, px(ball, 0.075), max(2, int(CAM.metres_to_px(0.075, 0.075))),
                   (0, 0, 220), -1)
    return img


def run(name, ball_fn, pillars, start=(-2.0, -0.5, 0.0), t_max=120.0, expect_reach=True):
    x, y, th = start
    follower = PathFollower()
    path, last_plan, plan_goal = None, -99.0, None
    dt, t, min_clear = 0.1, 0.0, 9.0
    t0 = time.time()
    while t < t_max:
        ball_true = ball_fn(t)
        frame = render((x, y), ball_true, pillars)
        det, red = detect_red_ball(frame, min_radius_px=2.5)
        ball = CAM.pixel_to_world(det.cx, det.cy, 0.075) if det else None
        moved = ball and plan_goal and math.hypot(ball[0] - plan_goal[0], ball[1] - plan_goal[1]) > 0.15
        if ball and (path is None or moved or t - last_plan > 3.0) and t - last_plan >= 1.0 \
                and follower.state not in ('ARRIVED', 'ALIGNING'):
            cm = build_costmap(frame, CAM, (x, y), red)
            path = plan_path(cm, (x, y), ball)
            last_plan, plan_goal = t, ball
        v, w = follower.update((x, y, th), ball, path)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        t += dt
        for p in pillars:
            min_clear = min(min_clear, math.hypot(p[0] - x, p[1] - y) - PILLAR_R - ROBOT_R)
        min_clear = min(min_clear, WALL - 0.06 - ROBOT_R - max(abs(x), abs(y)))
        if follower.state == ARRIVED and t > 1:
            break
    bt = ball_fn(t)
    d = math.hypot(bt[0] - x, bt[1] - y) if bt else None
    ok = (follower.state == ARRIVED and 0.3 < d < 0.55 and min_clear > 0.0) if expect_reach \
        else follower.state != ARRIVED
    print(f'{name:34s} state={follower.state:10s} dist={d if d is None else round(d,2)} '
          f'min_clearance={min_clear:.2f} t={t:5.1f}s ({time.time()-t0:.0f}s cpu) '
          f'{"PASS" if ok else "FAIL"}')
    assert ok, name


# row of pillars across the arena, ball hidden behind it (like the screenshot)
WALL_ROW = [(0.5, y) for y in (-1.6, -0.8, 0.0, 0.8, 1.6)]
GRID = [(x, y) for x in (-0.5, 0.5) for y in (-1.1, 0.0, 1.1)]

if __name__ == '__main__':
    run('ball behind pillar row', lambda t: (1.5, 0.5), WALL_ROW)
    run('ball behind 2x3 pillar grid', lambda t: (1.5, 0.5), GRID)
    run('ball moves to other side', lambda t: (1.5, 0.5) if t < 15 else (1.5, -1.5), WALL_ROW)
    run('ball spawned late', lambda t: (1.5, 0.5) if t > 4 else None, WALL_ROW)
    print('all OK')
