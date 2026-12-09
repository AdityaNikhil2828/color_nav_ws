
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import numpy as np


class OverheadDetector(Node):

    def __init__(self):
        super().__init__('overhead_detector')

        self.bridge = CvBridge()

        self.min_area = 5
        self.last_detection = None

        self.image_sub = self.create_subscription(
            Image,
            '/world_camera_sensor/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.debug_pub = self.create_publisher(
            Image,
            '/color_nav/debug_image',
            10
        )

        self.get_logger().info('================================')
        self.get_logger().info('OVERHEAD RED BALL DETECTOR STARTED')
        self.get_logger().info('Camera: /world_camera_sensor/image_raw')
        self.get_logger().info('================================')

    def image_callback(self, msg):

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as error:
            self.get_logger().error(f'Image error: {error}')
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Red colour HSV ranges
        lower_red1 = np.array([0, 100, 80])
        upper_red1 = np.array([10, 255, 255])

        lower_red2 = np.array([160, 100, 80])
        upper_red2 = np.array([179, 255, 255])

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)

        mask = cv2.bitwise_or(mask1, mask2)

        kernel = np.ones((3, 3), np.uint8)

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_OPEN,
            kernel
        )

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        # Find largest red contour
        candidates = [
            c for c in contours
            if cv2.contourArea(c) >= self.min_area
        ]

        if candidates:

            largest = max(
                candidates,
                key=cv2.contourArea
            )

            area = cv2.contourArea(largest)

            moments = cv2.moments(largest)

            if moments['m00'] > 0:

                cx = int(moments['m10'] / moments['m00'])
                cy = int(moments['m01'] / moments['m00'])

                # Mark the detected ball
                (x, y), radius = cv2.minEnclosingCircle(largest)

                cv2.circle(
                    frame,
                    (int(x), int(y)),
                    max(int(radius), 5),
                    (0, 255, 0),
                    2
                )

                cv2.circle(
                    frame,
                    (cx, cy),
                    4,
                    (255, 0, 0),
                    -1
                )

                cv2.putText(
                    frame,
                    f'RED BALL ({cx}, {cy}) Area: {area:.0f}',
                    (max(cx - 100, 5), max(cy - 15, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2
                )

                detection = (cx, cy)

                if detection != self.last_detection:
                    self.get_logger().info(
                        f'RED BALL DETECTED | '
                        f'X: {cx}, Y: {cy}, Area: {area:.1f}'
                    )
                    self.last_detection = detection

        else:
            self.last_detection = None

            cv2.putText(
                frame,
                'SEARCHING FOR RED BALL...',
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2
            )

        # Publish annotated camera image
        output = self.bridge.cv2_to_imgmsg(
            frame,
            encoding='bgr8'
        )

        output.header = msg.header

        self.debug_pub.publish(output)


def main(args=None):

    rclpy.init(args=args)

    node = OverheadDetector()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
