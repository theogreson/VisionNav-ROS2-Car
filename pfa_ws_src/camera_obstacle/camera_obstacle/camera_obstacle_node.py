import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import math


class CameraObstacleNode(Node):
    def __init__(self):
        super().__init__('camera_obstacle_node')

        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.bridge = CvBridge()

        # Subscribe to the shared camera feed
        self.create_subscription(Image, '/camera/image_raw', self.image_cb, 10)

        self.get_logger().info(
            'Camera obstacle detection ready '
            '(subscribed to /camera/image_raw)')

    # Triggered whenever a new image arrives
    def image_cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        # No flip needed here either
        height, width = frame.shape[:2]
        roi = frame[int(height * 0.6):, :]

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, 50, 150)

        cols = 9
        col_width = width // cols
        distances = []

        for i in range(cols):
            col_start = i * col_width
            col_end = col_start + col_width
            col_edges = edges[:, col_start:col_end]

            edge_count = cv2.countNonZero(col_edges)

            if edge_count > 50:
                dist = max(0.2, 1.5 - (edge_count / 100.0))
            else:
                dist = 3.0

            distances.append(dist)

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "base_link"
        scan.angle_min = -math.pi / 4
        scan.angle_max = math.pi / 4
        scan.angle_increment = (math.pi / 2) / cols
        scan.range_min = 0.1
        scan.range_max = 3.5
        scan.ranges = distances

        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = CameraObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
