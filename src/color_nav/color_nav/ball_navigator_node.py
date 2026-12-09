import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PointStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

from .ball_detector import detect_red_ball
from .overhead_map import OverheadCamera, build_costmap, plan_path
from .path_follower import ALIGNING, ARRIVED, IDLE, NAVIGATING, PathFollower

BALL_Z = 0.075   # ball centre height (m)


class BallNavigator(Node):
    """Find the red ball with the overhead camera, plan around obstacles, drive to it."""

    def __init__(self):
        super().__init__('ball_navigator')
        d = self.declare_parameter
        d('image_topic', '/world_camera_sensor/image_raw')
        d('model_states_topic', '/gazebo/model_states')
        d('robot_name', 'waffle_pi')
        d('scan_topic', '/scan')
        d('camera_x', 0.0)
        d('camera_y', 0.0)
        d('camera_z', 9.0)
        d('camera_hfov', 1.0)
        d('target_distance', 0.45)
        d('max_linear', 0.2)
        d('max_angular', 1.0)
        d('inflation', 0.31)
        d('map_extent', 3.5)
        p = lambda n: self.get_parameter(n).value   # noqa: E731

        self.cam_cfg = (p('camera_x'), p('camera_y'), p('camera_z'), p('camera_hfov'))
        self.robot_name = p('robot_name')
        self.inflation = p('inflation')
        self.extent = p('map_extent')
        self.follower = PathFollower(
            target_distance=p('target_distance'),
            max_linear=p('max_linear'), max_angular=p('max_angular'))

        self.bridge = CvBridge()
        self.pose = None                 # (x, y, yaw) ground truth from Gazebo
        self.ball = None                 # (x, y) world
        self.ball_time = 0.0
        self.path = None
        self.plan_goal = None
        self.last_plan = -99.0
        self.front_range = math.inf
        self.inflated_px = None
        self.frame_count = 0
        self.last_state = None
        self.warned_pose = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ball_pub = self.create_publisher(PointStamped, '/color_nav/ball_world', 10)
        self.debug_pub = self.create_publisher(Image, '/color_nav/overhead_debug_image', 10)
        self.create_subscription(Image, p('image_topic'), self.image_cb, qos_profile_sensor_data)
        self.create_subscription(ModelStates, p('model_states_topic'), self.states_cb, 10)
        self.create_subscription(LaserScan, p('scan_topic'), self.scan_cb, qos_profile_sensor_data)
        self.create_timer(0.1, self.control_cb)
        self.create_timer(3.0, self.pose_watchdog)
        self.get_logger().info('Ball navigator started: waiting for overhead camera + robot pose...')

    # ---- inputs -----------------------------------------------------------
    def states_cb(self, msg: ModelStates):
        if self.robot_name not in msg.name:
            return
        pose = msg.pose[msg.name.index(self.robot_name)]
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (pose.position.x, pose.position.y, yaw)
        self.model_names = list(msg.name)

    def pose_watchdog(self):
        if self.pose is None and not self.warned_pose:
            self.warned_pose = True
            self.get_logger().warn(
                f"No pose for model '{self.robot_name}' on /gazebo/model_states yet. "
                f"Models seen: {getattr(self, 'model_names', 'none')}. "
                "Set -p robot_name:=<name> if the robot has another name.")

    def scan_cb(self, msg: LaserScan):
        best, half = math.inf, math.radians(15.0)
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= half and msg.range_min < r < msg.range_max:
                best = min(best, r)
        self.front_range = best

    def image_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:   # noqa: BLE001
            self.get_logger().error(f'Overhead image error: {e}')
            return
        now = time.monotonic()
        h, w = frame.shape[:2]
        cam = OverheadCamera(*self.cam_cfg, width=w, height=h)

        det, red = detect_red_ball(frame, min_radius_px=2.5)
        if det is not None:
            new = cam.pixel_to_world(det.cx, det.cy, BALL_Z)
            if self.ball is not None and math.hypot(new[0] - self.ball[0], new[1] - self.ball[1]) < 0.5:
                new = (0.5 * new[0] + 0.5 * self.ball[0], 0.5 * new[1] + 0.5 * self.ball[1])
            if self.ball is None:
                self.get_logger().info(f'Overhead camera sees the red ball at x={new[0]:.2f} y={new[1]:.2f}')
            self.ball, self.ball_time = new, now
            pt = PointStamped()
            pt.header = msg.header
            pt.header.frame_id = 'world'
            pt.point.x, pt.point.y, pt.point.z = new[0], new[1], BALL_Z
            self.ball_pub.publish(pt)
        elif self.ball is not None and now - self.ball_time > 5.0:
            self.get_logger().info('Red ball lost from the overhead view.')
            self.ball, self.path, self.plan_goal = None, None, None

        busy = self.follower.state in (ALIGNING, ARRIVED)
        if self.ball is not None and self.pose is not None and not busy and now - self.last_plan >= 1.0:
            moved = (self.plan_goal is not None and
                     math.hypot(self.ball[0] - self.plan_goal[0], self.ball[1] - self.plan_goal[1]) > 0.15)
            if self.path is None or moved or now - self.last_plan > 3.0:
                cm = build_costmap(frame, cam, self.pose[:2], red,
                                   extent=self.extent, inflation=self.inflation)
                self.path = plan_path(cm, self.pose[:2], self.ball)
                self.inflated_px = cm.inflated_px
                self.last_plan, self.plan_goal = now, self.ball
                if self.path is None:
                    self.get_logger().warn('No collision-free path to the ball found.')
                else:
                    self.get_logger().info(f'Planned path with {len(self.path)} waypoints.')

        self.frame_count += 1
        if self.frame_count % 2 == 0:
            self.publish_debug(frame, cam, msg.header)

    def publish_debug(self, frame, cam, header):
        out = frame.copy()
        if self.inflated_px is not None and self.inflated_px.shape[:2] == out.shape[:2]:
            tint = out.copy()
            tint[self.inflated_px > 0] = (255, 120, 0)
            out = cv2.addWeighted(out, 0.7, tint, 0.3, 0)
        pix = lambda q, z=0.0: tuple(int(c) for c in cam.world_to_pixel(q[0], q[1], z))   # noqa: E731
        if self.path:
            cv2.polylines(out, [np.array([pix(q) for q in self.path])], False, (0, 255, 255), 2)
        if self.pose:
            cv2.circle(out, pix(self.pose[:2], 0.1), 8, (0, 255, 0), 2)
        if self.ball:
            cv2.circle(out, pix(self.ball, BALL_Z), 12, (0, 255, 0), 2)
        cv2.putText(out, self.follower.state, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        msg = self.bridge.cv2_to_imgmsg(out, encoding='bgr8')
        msg.header = header
        self.debug_pub.publish(msg)

    # ---- control ----------------------------------------------------------
    def control_cb(self):
        if self.pose is None:
            return
        lin, ang = self.follower.update(self.pose, self.ball, self.path, self.front_range)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(lin), float(ang)
        self.cmd_pub.publish(cmd)
        if self.follower.state != self.last_state:
            self.last_state = self.follower.state
            self.get_logger().info({
                IDLE: 'Waiting for the red ball to appear...',
                NAVIGATING: 'Driving towards the red ball',
                ALIGNING: 'Close enough -> turning to face the ball',
                ARRIVED: 'Reached the red ball -> stopped',
            }[self.follower.state])

    def stop_robot(self):
        for _ in range(10):
            self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = BallNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
