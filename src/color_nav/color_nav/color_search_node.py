import math
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

from .ball_detector import detect_red_ball
from .ball_follower import BallFollower, SEARCHING, TRACKING, ARRIVED


class ColorSearchNode(Node):
    """Spin until a red ball is seen, then drive up to it (visual servoing)."""

    def __init__(self):
        super().__init__('color_search_node')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('camera_hfov', 1.085)
        self.declare_parameter('ball_diameter', 0.15)
        self.declare_parameter('target_distance', 0.45)
        self.declare_parameter('max_linear', 0.18)
        self.declare_parameter('max_angular', 0.8)
        self.declare_parameter('search_angular', 0.5)
        self.declare_parameter('min_radius_px', 3.0)

        p = self.get_parameter
        self.follower = BallFollower(
            hfov=p('camera_hfov').value,
            ball_diameter=p('ball_diameter').value,
            target_distance=p('target_distance').value,
            max_linear=p('max_linear').value,
            max_angular=p('max_angular').value,
            search_angular=p('search_angular').value,
        )
        self.min_radius_px = p('min_radius_px').value

        self.bridge = CvBridge()
        self.latest_det = None
        self.latest_det_time = 0.0
        self.image_width = 640
        self.front_range = math.inf
        self.last_state = None

        self.cmd_pub = self.create_publisher(
            Twist, p('cmd_vel_topic').value, 10)
        self.debug_pub = self.create_publisher(
            Image, '/color_nav/front_debug_image', 10)
        self.create_subscription(
            Image, p('image_topic').value,
            self.image_callback, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, p('scan_topic').value,
            self.scan_callback, qos_profile_sensor_data)
        self.create_timer(0.1, self.control_callback)   # 10 Hz

        self.get_logger().info('Color search started: looking for a RED BALL...')

    # -- sensors -------------------------------------------------------------
    def scan_callback(self, msg: LaserScan):
        """Closest valid range within +/-15 deg of straight ahead."""
        best = math.inf
        half = math.radians(15.0)
        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))   # wrap to +/-pi
            if abs(angle) <= half and msg.range_min < r < msg.range_max:
                best = min(best, r)
        self.front_range = best

    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as error:   # noqa: BLE001
            self.get_logger().error(f'Camera error: {error}')
            return

        det, _ = detect_red_ball(frame, min_radius_px=self.min_radius_px)
        self.image_width = frame.shape[1]
        self.latest_det = det
        self.latest_det_time = time.monotonic()

        if det is not None:
            cv2.circle(frame, (int(det.cx), int(det.cy)),
                       int(det.radius), (0, 255, 0), 2)
            cv2.putText(frame, f'RED BALL d={self.follower.distance or 0:.2f}m',
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        else:
            cv2.putText(frame, 'SEARCHING...', (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out.header = msg.header
        self.debug_pub.publish(out)

    # -- control -------------------------------------------------------------
    def control_callback(self):
        now = time.monotonic()
        # Ignore a detection older than 0.3 s (camera stalled / dropped frames).
        det = self.latest_det if now - self.latest_det_time < 0.3 else None

        linear, angular = self.follower.update(
            det, self.image_width, self.front_range, now)

        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)

        if self.follower.state != self.last_state:
            self.last_state = self.follower.state
            messages = {
                SEARCHING: 'No ball in view -> rotating to search',
                TRACKING: 'RED BALL detected -> moving towards it',
                ARRIVED: 'Reached the red ball -> stopped',
            }
            self.get_logger().info(messages[self.follower.state])

    def stop_robot(self):
        for _ in range(10):
            self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ColorSearchNode()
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
