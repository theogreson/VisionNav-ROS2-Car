# PFA Autonomous Car

![PFA Autonomous Car banner](assets/pfa-banner.svg)

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-1A73E8)
![Platform](https://img.shields.io/badge/Platform-Ubuntu_22.04-E95420)
![License](https://img.shields.io/badge/License-Apache_2.0-34D399)

ROS 2 workspace for a camera-equipped, mecanum-wheel mobile robot. It bridges
physical sensors over MQTT, produces camera and optical-flow odometry data,
detects obstacles, and forwards high-level `cmd_vel` commands to the vehicle.
The goal is low-cost mapping and navigation using a USB camera and an IMU
instead of a dedicated LiDAR.

## Highlights

- **Live camera stream** published as standard ROS 2 `sensor_msgs/Image`
- **Vision obstacle detection** converted into a nine-ray `LaserScan`
- **Sensor fusion inputs** for ultrasonic range, acceleration, and yaw rate
- **Optical-flow odometry** with yaw integration and TF broadcasting
- **MQTT command bridge** between Nav2 and the physical vehicle controller
- **Single-node launch** for all camera and telemetry components

## Hardware

| Component | Role |
| --- | --- |
| Raspberry Pi 5 | Runs the vision processing and the MQTT client |
| USB camera | Video input for obstacle detection and optical flow |
| ESP32 | Low-level controller: sensor drivers and motion control |
| HC-SR04 | Ultrasonic distance sensor (read by the ESP32) |
| MPU6050 | IMU providing yaw rate and acceleration (read by the ESP32) |
| Mecanum wheels + motors | Holonomic drive, so `linear_y` (strafing) is supported |
| Mosquitto broker | MQTT link between the Pi and the ESP32 |

<p align="center">
  <img src="assets/robot-chassis.png" alt="Four-wheel mecanum robot chassis" width="360">
</p>

The ESP32 firmware is in [`firmware/esp32_controller`](firmware/esp32_controller).

```mermaid
flowchart TB
    subgraph PI[Raspberry Pi 5 - ROS 2]
        CAM[USB Camera] --> ROS[ROS 2 nodes]
    end
    ROS <-->|MQTT| BROKER[(Mosquitto broker)]
    subgraph ESP[ESP32]
        MC[MQTT client] --> MOT[Motion controller]
        US[HC-SR04 driver] -->|telemetry| MC
        IMU[MPU6050 driver] -->|telemetry| MC
    end
    BROKER <--> MC
    MOT --> WHEELS[Mecanum motors]
```

## Repository layout

```text
pfa_ws_src/                    ROS 2 workspace (Nav2 / mapping mode)
firmware/esp32_controller/     ESP32 firmware: mecanum drive, HC-SR04, MPU6050
reactive/                      Standalone reactive mode for the Raspberry Pi
assets/                        Images used in this README
```

## System overview

```mermaid
flowchart LR
    CAR[(ESP32 Controller)] -->|MQTT JSON| SB[Sensor Bridge]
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

## Results

Indoor tests were run with the robot moving through a room with plenty of
visual landmarks, and the output was monitored live in RViz.

<p align="center">
  <img src="assets/rviz-costmap.jpg" alt="RViz view of the camera-based scan, odometry and map around the robot" width="720">
</p>

What worked:

- The camera stream and MPU6050 data are acquired and used together in ROS 2.
- The estimated trajectory stays consistent with the robot's real motion.
- Combining the camera with the IMU yaw rate improves the pose estimate,
  especially when the robot turns.
- The camera-based scan gives a LiDAR-like view of the surroundings without a
  physical LiDAR.

Known limitations:

- Map quality depends heavily on the visual texture of the environment.
- When features are lost or hard to match, the pose estimate drifts and the
  map becomes less accurate.
- The camera "scan" is estimated from edge density, not measured distance.
- A real LiDAR or wheel encoders would significantly improve accuracy.

## ESP32 firmware

[`firmware/esp32_controller/esp32_controller.ino`](firmware/esp32_controller/esp32_controller.ino)
drives the four mecanum wheels, reads the HC-SR04 and the MPU6050, and talks
to the Raspberry Pi over MQTT.

Build with the Arduino IDE (ESP32 Arduino core 3.x, for `ledcAttach`) and the
`PubSubClient` library. Before flashing, create your credentials file:

```bash
cd firmware/esp32_controller
cp secrets.example.h secrets.h   # then edit Wi-Fi SSID, password and broker IP
```

`secrets.h` is ignored by Git.

| MQTT topic | Direction | Payload |
| --- | --- | --- |
| `robot/cmd` | Pi → ESP32 | One character: `F` forward, `B` back, `L`/`R` strafe, `S` stop |
| `robot/ultrasonic` | ESP32 → Pi | Distance in cm, e.g. `42.5` (`999` = no echo) |
| `robot/imu` | ESP32 → Pi | `{"pitch","roll","yaw","ax","ay","az"}` (degrees, g) |

The firmware also refuses `F`/`B` when the ultrasonic distance is under 30 cm,
and runs a 3-second forward motor test on every boot.

> **Note:** the ROS 2 bridge nodes currently use `car/sensors` and
> `car/cmd_vel` with a different JSON format, so the firmware and the ROS 2
> workspace are not yet wired together directly.

## Reactive mode

[`reactive/pi_controller.py`](reactive/pi_controller.py) is a standalone
(non-ROS) controller for the Raspberry Pi. It detects objects with
MobileNet-SSD, estimates their distance from their known width, and runs a
forward / stop / turn state machine that sends commands on `robot/cmd`. It
also serves the annotated video at `http://<pi-ip>:8080/stream.mjpg` and
publishes dashboard telemetry on `robot/status`, `robot/distance`,
`robot/object`, `robot/decision` and `robot/fps`.

It needs `opencv-python`, `numpy`, `flask` and `paho-mqtt`, plus the
MobileNet-SSD Caffe files `deploy.prototxt` and
`mobilenet_iter_73000.caffemodel` in the working directory (the model file is
not stored in this repository).

```bash
cd reactive
python3 pi_controller.py
```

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
