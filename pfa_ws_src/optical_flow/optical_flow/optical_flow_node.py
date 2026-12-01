import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from sensor_msgs.msg import Image
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
import tf2_ros
import cv2
import numpy as np
import math


class OpticalFlowNode(Node):
    def __init__(self):
        super().__init__('optical_flow_node')

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.bridge = CvBridge()

        self.yaw_rate = 0.0
        self.current_yaw = 0.0

        # Subscriptions
        self.create_subscription(Float32, '/imu/yaw_rate', self.imu_cb, 10)
        self.create_subscription(Image, '/camera/image_raw', self.image_cb, 10)

        self.x = 0.0
        self.y = 0.0
        self.prev_gray = None
        self.last_time = self.get_clock().now()

        self.camera_height = 0.12
        self.focal_length = 200.0

        self.get_logger().info(
            'Optical flow ready (subscribed to /camera/image_raw)')

    def imu_cb(self, msg):
        self.yaw_rate = msg.data

    # This replaces process_frame and is triggered every time a new image arrives
    def image_cb(self, msg):
        # Convert ROS 2 message back to OpenCV format
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        # No flip needed here, the publisher already did it
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        if dt <= 0:
            self.prev_gray = gray.copy()
            return

        self.current_yaw += self.yaw_rate * dt * math.pi / 180.0

        if self.prev_gray is not None:
            p0 = cv2.goodFeaturesToTrack(
                self.prev_gray, maxCorners=80, qualityLevel=0.3,
                minDistance=7, blockSize=7)

            vx, vy = 0.0, 0.0

            if p0 is not None and len(p0) >= 5:
                p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, p0, None)

                if p1 is not None:
                    good_new = p1[st == 1]
                    good_old = p0[st == 1]

                    if len(good_new) >= 3:
                        flow = good_new - good_old
                        avg_dx = float(np.median(flow[:, 0]))
                        avg_dy = float(np.median(flow[:, 1]))

                        scale = self.camera_height / self.focal_length
                        vx = -avg_dy * scale / dt
                        vy = -avg_dx * scale / dt

            cos_y = math.cos(self.current_yaw)
            sin_y = math.sin(self.current_yaw)
            self.x += (vx * cos_y - vy * sin_y) * dt
            self.y += (vx * sin_y + vy * cos_y) * dt

            self.publish_odom(vx, vy, now)

        self.prev_gray = gray.copy()

    def publish_odom(self, vx, vy, stamp):
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        half_yaw = self.current_yaw / 2.0
        odom.pose.pose.orientation.z = math.sin(half_yaw)
        odom.pose.pose.orientation.w = math.cos(half_yaw)

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = self.yaw_rate * math.pi / 180.0

        odom.pose.covariance[0] = 0.1
        odom.pose.covariance[7] = 0.1
        odom.pose.covariance[35] = 0.05
        odom.twist.covariance[0] = 0.1
        odom.twist.covariance[7] = 0.1

        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(half_yaw)
        t.transform.rotation.w = math.cos(half_yaw)

        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OpticalFlowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
