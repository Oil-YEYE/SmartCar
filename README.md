# SmartCar
![SmartCar Demo](docs/diagrams/SmartCar-13s.gif)
SmartCar is a two-wheel differential-drive robot for indoor mapping and navigation.
It serves as a basic reference for you to iterate on your project, also to study.
## Features and Implementation
- Custom 3D-printed structural component
- Differential drive kinematics
- PID closed-loop motor control
- Wheel encoder odometry
- Wi-Fi communication (HTTP & TCP)
- 2D LiDAR integration
- SLAM mapping with SLAM Toolbox
- AMCL localization
- Autonomous navigation with Nav2
- Unified system launch

## System Architecture
![Communication Architecture](docs/diagrams/SmartCarsystem.drawio.png)
### Input your IP address in your Web browser for debugging
![Web Terminal](docs/diagrams/WebTerminal.png)


## Hardware
| Component | Model / Specification | Quantity |
|---|---|:---:|
| Microcontroller | ESP32-S3-DevKitC-1-N16R8 | 1 |
| Motor Driver | D153C | 1 |
| DC Gear Motor | 12V DC Motor with Quadrature Encoder | 2 |
| LiDAR | Xiaomi LDS LiDAR (Compatible with STYTJ02YM / B106GL) | 1 |
| Battery | 12V 2600mAh | 1 |
| Drive Wheel |  70 mm diameter, 26 mm width | 2 |
| Others |  | some |
### Robot Parameters
| Parameter | Value |
|---|---|
| Drive Type | Differential Drive |
| Wheel Radius | 0.035 m |
| Wheel Separation | 0.186 m |
| Gear Ratio | 45:1 |
| Encoder Resolution | 11 PPR |
| Counts per Wheel Revolution | 1980 CPR |
### Explanation
There are numerous other components. The overall structure is assembled from 3D-printed parts, with the design files located in `docs` folder.  
About motor parameters, I recommend purchasing the motors with the same specification as above.  
Encoder wire is 2.0mm-to-2.54mm 6P x2 , This is the only specialized cable.
> Don't forget to prepare the screws and nuts.
## Installation
### Network Configuration

> [!IMPORTANT]
> Replace `192.168.0.135` with your ESP32's actual IP address
> in the following files before running the robot.
### Requirements

- Ubuntu
- ROS 2
- Navigation2
- SLAM Toolbox
- PlatformIO

### ESP32 Firmware

Open `firmware/esp32_s3` in PlatformIO, configure
the Wi-Fi credentials, and upload the firmware
to the ESP32-S3.  

`platformio.ini`  
`motor_bridge.py`  
`encoder_bridge.py`  
`lidar_bridge.py`

Make sure the ESP32 and the host PC are connected to the same Wi-Fi network.
### ROS 2 Workspace

Clone and build the workspace.
## Quickstart
## Quickstart

Power on the robot and ensure that the ESP32 and the host PC
are connected to the same network.

> [!IMPORTANT]
> Before using autonomous navigation, you must first create
> and save a map of your environment using SLAM Toolbox.
> If you already have a valid map, skip the mapping step.

### Manual Mapping

Source the workspace in each terminal.

```bash
source ~/SmartCar/install/setup.bash
```

**Terminal 1 — Launch the robot bridge nodes**

```bash
ros2 launch control_bridge control_bridge.launch.py
```

**Terminal 2 — Launch SLAM Toolbox**

```bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=$HOME/SmartCar/src/control_bridge/config/mapper_params_online_async.yaml \
  use_sim_time:=false
```

**Terminal 3 — Manual control**

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Drive the robot around the environment to build the map.

**Terminal 4 — Save the map**

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/myroom
```

Stop all mapping processes before launching autonomous navigation.

### Launch the Robot

> [!IMPORTANT]
> Update the default map and navigation configuration paths
> in `full_system.launch.py` before the first launch.

```bash
cd ~/SmartCar
source install/setup.bash
ros2 launch control_bridge full_system.launch.py \
  map:=$HOME/maps/myroom.yaml \
  params_file:=$HOME/SmartCar/src/control_bridge/config/nav2_params.yaml
```

### Autonomous Navigation

1. Select `2D Pose Estimate` in RViz2 to set the robot's
   initial position and orientation.
2. Verify that the LiDAR scan aligns with the map.
3. Select `Nav2 Goal` to specify the target position
   and orientation.
4. The robot will automatically plan and follow a path
   to the destination.
## Acknowledgements

### ROS 2

- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)
- [Navigation2](https://docs.nav2.org/)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
- [Teleop Twist Keyboard](https://github.com/ros2/teleop_twist_keyboard)

### ESP32

- [PlatformIO](https://platformio.org/)
- [Arduino ESP32](https://github.com/espressif/arduino-esp32)
- [ESP32Encoder](https://github.com/madhephaestus/ESP32Encoder)
- [QuickPID](https://github.com/Dlloydev/QuickPID)
- [LDS](https://github.com/kaiaai/LDS)