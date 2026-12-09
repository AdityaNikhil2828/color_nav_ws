"""Closed-loop test: render pinhole camera -> detector -> controller -> unicycle."""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from color_nav.ball_detector import detect_red_ball          # noqa: E402
from color_nav.ball_follower import BallFollower, ARRIVED, SEARCHING  # noqa: E402

W, H, HFOV, D = 640, 480, 1.085, 0.15
F = (W / 2) / math.tan(HFOV / 2)


def render(pose, ball, distractor=None):
    img = np.full((H, W, 3), 128, np.uint8)
    x, y, th = pose
    for pos, shape in ((ball, 'ball'), (distractor, 'bar')):
        if pos is None:
            continue
        dx, dy = pos[0] - x, pos[1] - y
        fwd = dx * math.cos(th) + dy * math.sin(th)
        left = -dx * math.sin(th) + dy * math.cos(th)
        if fwd < 0.05:
            continue
        u = W / 2 - F * left / fwd
        if shape == 'ball':
            cv2.circle(img, (int(u), H // 2), max(1, int(F * (D / 2) / fwd)),
                       (0, 0, 220), -1)
        else:   # thin red bar: must be rejected as non-round
            cv2.rectangle(img, (int(u) - 40, H // 2 - 3), (int(u) + 40, H // 2 + 3),
                          (0, 0, 220), -1)
    return img


def run(pose, ball_fn, distractor=None, t_max=90.0):
    ctrl = BallFollower(ball_diameter=D, hfov=HFOV)
    dt, t = 0.1, 0.0
    x, y, th = pose
    while t < t_max:
        ball = ball_fn(t)
        det, _ = detect_red_ball(render((x, y, th), ball, distractor))
        v, w = ctrl.update(det, W, math.inf, t)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        t += dt
        if ctrl.state == ARRIVED and t > 1.0:
            break
    dist = math.hypot(ball_fn(t)[0] - x, ball_fn(t)[1] - y)
    return ctrl.state, dist, t


def check(name, pose, ball_fn, distractor=None):
    state, dist, t = run(pose, ball_fn, distractor)
    ok = state == ARRIVED and 0.3 < dist < 0.55
    print(f'{name:38s} state={state:8s} dist={dist:.2f} m  t={t:5.1f}s  '
          f'{"PASS" if ok else "FAIL"}')
    assert ok, name


def test_all():
    check('ball ahead',              (0, 0, 0),       lambda t: (2.0, 0.0))
    check('ball to the left, off-axis', (0, 0, 0),    lambda t: (1.5, 1.5))
    check('ball BEHIND the robot',   (0, 0, 0),       lambda t: (-2.0, 0.3))
    check('ball spawned after 5 s',  (0, 0, 0),
          lambda t: (1.5, -1.0) if t > 5 else (1e6, 1e6))
    check('ball + red bar distractor', (0, 0, 0),     lambda t: (2.0, 0.5),
          distractor=(1.0, -0.8))
    check('ball moves while chased', (0, 0, 0),
          lambda t: (2.0, 0.0 + 0.1 * min(t, 10)))


def test_no_ball_keeps_searching():
    state, _, _ = run((0, 0, 0), lambda t: (1e6, 1e6), t_max=10)
    assert state == SEARCHING


if __name__ == '__main__':
    test_all()
    test_no_ball_keeps_searching()
    print('all OK')
