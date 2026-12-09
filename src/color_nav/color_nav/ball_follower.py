"""Search / track / approach controller (no ROS imports, so it can be unit tested)."""
import math
from typing import Optional, Tuple

from .ball_detector import Detection

SEARCHING = 'SEARCHING'
TRACKING = 'TRACKING'
ARRIVED = 'ARRIVED'


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


class BallFollower:

    def __init__(
        self,
        hfov=1.085,              # camera horizontal FOV (rad); TB3 waffle_pi
        ball_diameter=0.15,      # m, must match models/red_ball
        target_distance=0.45,    # m, stop this far from the ball (camera->centre)
        resume_distance=0.70,    # m, ball moved further than this -> chase again
        max_linear=0.18,         # m/s
        max_angular=0.8,         # rad/s
        search_angular=0.5,      # rad/s
        k_angular=1.2,
        k_linear=0.6,
        turn_first_error=0.45,   # |normalised error| above which we only rotate
        lost_timeout=1.0,        # s without a detection before searching again
        obstacle_stop=0.20,      # m, lidar range in front that blocks forward motion
    ):
        self.hfov = hfov
        self.ball_diameter = ball_diameter
        self.target_distance = target_distance
        self.resume_distance = resume_distance
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.search_angular = search_angular
        self.k_angular = k_angular
        self.k_linear = k_linear
        self.turn_first_error = turn_first_error
        self.lost_timeout = lost_timeout
        self.obstacle_stop = obstacle_stop

        self.state = SEARCHING
        self.last_seen_time = None
        self.last_error = 0.0       # sign tells which side the ball was last seen
        self.distance = None        # last estimated distance (m)

    def estimate_distance(self, det: Detection, image_width: int) -> float:
        focal_px = (image_width / 2.0) / math.tan(self.hfov / 2.0)
        return focal_px * self.ball_diameter / (2.0 * det.radius)

    def update(
        self,
        det: Optional[Detection],
        image_width: int,
        front_range: float,
        now: float,
    ) -> Tuple[float, float]:
        """Return (linear.x, angular.z)."""
        if det is not None:
            self.last_seen_time = now
            self.last_error = (det.cx - image_width / 2.0) / (image_width / 2.0)
            self.distance = self.estimate_distance(det, image_width)
        lost_for = (math.inf if self.last_seen_time is None
                    else now - self.last_seen_time)

        # ---- state transitions -------------------------------------------
        if det is not None and self.state == SEARCHING:
            self.state = TRACKING
        elif self.state == TRACKING:
            if det is None and lost_for > self.lost_timeout:
                self.state = SEARCHING
            elif det is not None and self._close_enough(front_range):
                self.state = ARRIVED
        elif self.state == ARRIVED:
            if det is None and lost_for > self.lost_timeout:
                self.state = SEARCHING
            elif det is not None and self.distance > self.resume_distance:
                self.state = TRACKING

        # ---- outputs -----------------------------------------------------
        if self.state == SEARCHING:
            # Spin toward the side where the ball was last seen (default left).
            direction = -1.0 if self.last_error > 0.0 else 1.0
            return 0.0, direction * self.search_angular

        if self.state == ARRIVED:
            return 0.0, 0.0

        # TRACKING
        error = self.last_error
        angular = _clamp(-self.k_angular * error,
                         -self.max_angular, self.max_angular)
        if det is None:
            # Briefly lost (e.g. ball left the frame while turning): keep
            # turning toward where it was, but don't drive blind.
            return 0.0, _clamp(angular, -self.search_angular, self.search_angular)

        if abs(error) > self.turn_first_error or front_range < self.obstacle_stop:
            return 0.0, angular

        linear = _clamp(self.k_linear * (self.distance - self.target_distance),
                        0.0, self.max_linear)
        if self.distance > self.target_distance + 0.05:
            linear = max(linear, 0.03)   # avoid stalling just before the target
        linear *= 1.0 - abs(error) / self.turn_first_error
        return linear, angular

    def _close_enough(self, front_range: float) -> bool:
        if self.distance <= self.target_distance:
            return True
        # Something is right in front of us while the ball is centred: it is
        # the ball (or too close to it) -> stop instead of pushing.
        return front_range < self.obstacle_stop and abs(self.last_error) < 0.3
