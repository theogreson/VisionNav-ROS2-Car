from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='camera_publisher',
            executable='camera',
            name='camera_node',
            output='screen',
        ),
        Node(
            package='camera_obstacle',
            executable='detect',
            name='camera_obstacle_node',
            output='screen',
        ),
        Node(
            package='sensor_bridge',
            executable='sensors',
            name='sensor_bridge_node',
            output='screen',
        ),
        Node(
            package='mqtt_bridge_node',
            executable='bridge',
            name='mqtt_bridge_node',
            output='screen',
        ),
        Node(
            package='optical_flow',
            executable='optical_flow_node',
            name='optical_flow_node',
            output='screen',
        ),
    ])
