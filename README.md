# PFA Autonomous Car

![PFA Autonomous Car banner](assets/pfa-banner.svg)

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-1A73E8)
![Platform](https://img.shields.io/badge/Platform-Ubuntu_22.04-E95420)
![License](https://img.shields.io/badge/License-Apache_2.0-34D399)

ROS 2 workspace for a camera-equipped autonomous RC car. It bridges physical
sensors over MQTT, produces camera and optical-flow odometry data, detects
obstacles, and forwards high-level `cmd_vel` commands to the vehicle.

## Highlights

- **Live camera stream** published as standard ROS 2 `sensor_msgs/Image`
- **Vision obstacle detection** converted into a nine-ray `LaserScan`
- **Sensor fusion inputs** for ultrasonic range, acceleration, and yaw rate
- **Optical-flow odometry** with yaw integration and TF broadcasting
- **MQTT command bridge** between Nav2 and the physical vehicle controller
- **Single-node launch** for all camera and telemetry components

## System overview

```mermaid
flowchart LR
    CAR[(RC Vehicle)] -->|MQTT JSON| SB[Sensor Bridge]
    SB -->|Range| R[/ultrasonic/range/]
    SB -->|IMU| I[/imu/data_raw/]
    SB -->|Yaw| Y[/imu/yaw_rate/]

    CAM[V4L2 Camera] --> CP[Camera Publisher]
    CP -->|Image| CO[Obstacle Detection]
    CP -->|Image| OF[Optical Flow]
    CO -->|LaserScan| SC[/scan/]
    OF -->|Odometry + TF| OD[/odom/]

    OD --> NAV[Nav2]
    SC --> NAV
    R --> NAV
    NAV -->|Twist| MQTT[MQTT Bridge]
    MQTT -->|MQTT JSON| CAR
```

## Packages

| Package | Purpose |
| --- | --- |
| `camera_publisher` | Captures frames from a V4L2 camera and publishes `/camera/image_raw` |
| `camera_obstacle` | Converts camera edges into nine-segment `/scan` LaserScan data |
| `sensor_bridge` | Converts MQTT sensor JSON into ROS 2 range and IMU messages |
| `mqtt_bridge_node` | Publishes `/cmd_vel` velocity commands to MQTT |
| `optical_flow` | Estimates position from camera motion and IMU yaw, publishing `/odom` |
| `pfa_nav` | Contains Nav2 configuration and the workspace launch file |

## Data flow

```text
Camera -> /camera/image_raw -> obstacle detection -> /scan
                          \-> optical flow -> /odom -> Nav2

MQTT car/sensors -> sensor bridge -> /ultrasonic/range
                                   -> /imu/data_raw
                                   -> /imu/yaw_rate

Nav2 /cmd_vel -> MQTT car/cmd_vel -> vehicle controller
```

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- A camera exposed through V4L2
- Mosquitto or another MQTT broker
- Python dependencies: `paho-mqtt`
- ROS dependencies: `cv_bridge`, `nav_msgs`, `sensor_msgs`, `std_msgs`,
  `geometry_msgs`, `tf2_ros`, and `nav2_bringup`

Install the ROS dependencies:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-cv-bridge ros-humble-vision-opencv \
  ros-humble-nav2-bringup ros-humble-tf2-ros python3-opencv \
  mosquitto mosquitto-clients python3-paho-mqtt
```

## Build

```bash
cd /path/to/pfa_backup/pfa_ws_src
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

Start Mosquitto:

```bash
mosquitto
```

Launch the robot nodes:

```bash
source /opt/ros/humble/setup.bash
cd /path/to/pfa_backup/pfa_ws_src
source install/setup.bash
ros2 launch pfa_nav pfa.launch.py
```

The launch file starts the camera, obstacle detector, sensor bridge, MQTT
command bridge, and optical-flow node.

Useful camera overrides:

```bash
ros2 run camera_publisher camera \
  --ros-args -p device:=0 -p frame_width:=320 \
  -p frame_height:=240 -p fps:=20 -p flip_180:=true
```

Useful MQTT overrides:

```bash
ros2 run mqtt_bridge_node bridge \
  --ros-args -p mqtt_broker:=localhost \
  -p mqtt_port:=1883 -p mqtt_topic:=car/cmd_vel

ros2 run sensor_bridge sensors \
  --ros-args -p mqtt_broker:=localhost \
  -p mqtt_port:=1883 -p mqtt_topic:=car/sensors
```

## MQTT message formats

Sensor JSON received on `car/sensors`:

```json
{
  "distance": 75,
  "yaw_rate": 2.5,
  "ax": 0.1,
  "ay": -0.02
}
```

- `distance` is in centimeters.
- `yaw_rate` is in degrees per second.
- `ax` and `ay` are in g.

Command JSON published to `car/cmd_vel`:

```json
{
  "linear_x": 0.25,
  "linear_y": 0.0,
  "angular_z": 0.1
}
```

## Nav2

The Nav2 parameters are stored in `pfa_nav/config/nav2_params.yaml`. They
configure `/odom`, `base_link`, `map`, the ultrasonic costmap source, and a
regulated pure-pursuit controller.

Before using Nav2 on real hardware, provide the remaining robot bringup:
static transforms, robot base launch configuration, a map or SLAM source,
and the full Nav2 launch sequence. Optical-flow odometry is not closed-loop
encoder odometry and requires tuning and real-world validation.

## Development checks

```bash
cd pfa_ws_src
colcon test
colcon test-result --verbose
```

Generated `build/`, `install/`, and `log/` directories are intentionally
excluded from Git.

## License

This project is licensed under the Apache License 2.0. See [LICENSE](LICENSE).
