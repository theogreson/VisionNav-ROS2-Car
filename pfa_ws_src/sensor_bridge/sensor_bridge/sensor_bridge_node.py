import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range, Imu
from std_msgs.msg import Float32
import paho.mqtt.client as mqtt
import json
import math


class SensorBridgeNode(Node):
    def __init__(self):
        super().__init__('sensor_bridge_node')
        self.declare_parameter('mqtt_broker', 'localhost')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('mqtt_topic', 'car/sensors')

        # ROS 2 Publishers
        self.range_pub = self.create_publisher(
            Range, '/ultrasonic/range', 10)
        self.imu_pub = self.create_publisher(
            Imu, '/imu/data_raw', 10)
        self.yaw_pub = self.create_publisher(
            Float32, '/imu/yaw_rate', 10)

        # MQTT setup
        try:
            client_api = getattr(mqtt, 'CallbackAPIVersion', None)
            if client_api is not None:
                self.mqtt_client = mqtt.Client(
                    callback_api_version=client_api.VERSION1)
            else:
                self.mqtt_client = mqtt.Client()
        except TypeError:
            self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_connect
        self.mqtt_client.on_message = self.on_message
        broker = self.get_parameter('mqtt_broker').value
        port = self.get_parameter('mqtt_port').value
        self.mqtt_topic = self.get_parameter('mqtt_topic').value
        self.mqtt_client.connect_async(broker, port)
        self.mqtt_client.loop_start()

        self.get_logger().info('Sensor bridge ready')

    def on_connect(self, client, userdata, flags, rc):
        self.get_logger().info(f'MQTT connected rc={rc}')
        if rc == 0:
            client.subscribe(self.mqtt_topic)
        else:
            self.get_logger().error(f'MQTT connection rejected rc={rc}')

    def on_message(self, client, userdata, msg):
        try:
            data = json.loads(msg.payload.decode())
        except Exception as e:
            self.get_logger().error(
                f"JSON parse error: {e}")
            return

        stamp = self.get_clock().now().to_msg()

        # --- Ultrasonic Range ---
        range_msg = Range()
        range_msg.header.stamp = stamp
        range_msg.header.frame_id = 'ultrasonic_link'
        range_msg.radiation_type = Range.ULTRASOUND
        range_msg.field_of_view = 0.26
        range_msg.min_range = 0.02
        range_msg.max_range = 4.0
        dist_m = float(
            data.get("distance", 999)) / 100.0
        range_msg.range = max(0.02, min(4.0, dist_m))
        self.range_pub.publish(range_msg)

        # --- Yaw Rate (simple Float32) ---
        yaw_msg = Float32()
        yaw_msg.data = float(data.get("yaw_rate", 0.0))
        self.yaw_pub.publish(yaw_msg)

        # --- Full IMU message ---
        imu_msg = Imu()
        imu_msg.header.stamp = stamp
        imu_msg.header.frame_id = 'imu_link'

        # Gyro: convert deg/s to rad/s
        imu_msg.angular_velocity.z = float(
            data.get("yaw_rate", 0.0)) * math.pi / 180.0

        # Accel: convert g to m/s²
        imu_msg.linear_acceleration.x = float(
            data.get("ax", 0.0)) * 9.81
        imu_msg.linear_acceleration.y = float(
            data.get("ay", 0.0)) * 9.81

        # Covariances (unknown = -1)
        imu_msg.orientation_covariance[0] = -1.0
        imu_msg.angular_velocity_covariance[0] = 0.01
        imu_msg.linear_acceleration_covariance[0] = 0.1

        self.imu_pub.publish(imu_msg)

    def destroy_node(self):
        if hasattr(self, 'mqtt_client'):
            self.mqtt_client.loop_stop()
            self.mqtt_client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SensorBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
