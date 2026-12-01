import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import paho.mqtt.client as mqtt
import json


class MqttBridgeNode(Node):
    def __init__(self):
        super().__init__('mqtt_bridge_node')
        self.declare_parameter('mqtt_broker', 'localhost')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('mqtt_topic', 'car/cmd_vel')
        self.mqtt_broker = self.get_parameter('mqtt_broker').value
        self.mqtt_port = self.get_parameter('mqtt_port').value
        self.mqtt_topic = self.get_parameter('mqtt_topic').value

        try:
            client_api = getattr(mqtt, 'CallbackAPIVersion', None)
            if client_api is not None:
                self.mqtt_client = mqtt.Client(
                    callback_api_version=client_api.VERSION1)
            else:
                self.mqtt_client = mqtt.Client()
        except TypeError:
            self.mqtt_client = mqtt.Client()
        try:
            self.mqtt_client.connect_async(
                self.mqtt_broker, self.mqtt_port, 60)
            self.mqtt_client.loop_start()
            self.get_logger().info(
                f'Connected to host MQTT Broker at {self.mqtt_broker}')
        except Exception as e:
            self.get_logger().error(f"MQTT Connection Failed: {str(e)}")

        # Subscribe to high-level velocity commands
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.velocity_callback,
            10)
        self.get_logger().info("Listening on ROS 2 topic: /cmd_vel")

    def velocity_callback(self, msg):
        # Extract linear_x, linear_y, and angular_z velocity components.
        payload = {
            "linear_x": round(msg.linear.x, 2),
            "linear_y": round(msg.linear.y, 2),
            "angular_z": round(msg.angular.z, 2)
        }

        json_payload = json.dumps(payload)
        if self.mqtt_client.is_connected():
            result = self.mqtt_client.publish(self.mqtt_topic, json_payload)
            if result.rc == mqtt.MQTT_ERR_SUCCESS:
                self.get_logger().debug(
                    f'Published to MQTT: {json_payload}')
            else:
                self.get_logger().error(
                    f'MQTT publish failed rc={result.rc}')
        else:
            self.get_logger().warn('MQTT broker is not connected')

    def destroy_node(self):
        self.mqtt_client.loop_stop()
        self.mqtt_client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MqttBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
