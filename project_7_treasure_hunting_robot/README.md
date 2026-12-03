# Project 7 - Treasure Hunting Robot

A simulated differential-drive robot used to show sensor integration. Built using C++20, ROS2, and Gazebo.

---

## Demo

https://github.com/user-attachments/assets/f663629a-85c8-4196-ba99-316f23f67c75

### Gazebo GUI

https://github.com/user-attachments/assets/8b66aa51-88bf-4127-818f-8e8bbd746e35

---

## Overview

This project introduces a robot that hunts for treasure by analyzing colors on the ground, keeps track of its position in the world, and places markers in the visualization software to visualize where to go. The robot features a differential drive system for movement, a downward facing camera to capture images of the ground, a lidar to detect obstacles around it, and IMU and odometry data to support localization.

The robot finds the treasure by reading, via images taken with the camera, a series of colored circles on the ground as it moves over them. The color of each circle in the series is decoded to determine the coordinates of the next circle to be observed, with the final circle containing the treasure. When the robot decodes a color to determine the next coordinates, it places a marker in RViz at that position. The lidar scans detect obstacles in the world to be rendered in RViz. The IMU's data is used to construct a velocimeter showing how fast the robot is moving in any given direction and is also coupled with odometry data to estimate the robot's position in the world. This is important as the robot's approximate position in the world is necessary to place markers at the correct location given by the coordinates received from each cirlce. 

---

## System Architecture

### `RobotController`

Responsibilities:

* Reads keyboard input
* Publishes velocity commands to `/cmd_vel` for consumption by Gazebo's DiffDrive system
  
A more detailed overview of the robot controller's architecture can be found in the Project 4 README.

### `ImageDecoder`

Responsibilities:

* Subscribes to the `/camera/raw_images` topic
* Publishes to the `/hint_coordinates` topic
* Converts received ROS images into OpenCV images using CvBridge
* Determines the dominant color of the image using K-means Clustering
* Uses the determined color to produce to coordinates of the location of the next circle in the series
* Publishes the coordinates for the next circle and the coordinates of the current circle to `/hint_coordinates` to be consumed by the Coordinates Processor.

### `CoordinatesProcessor`

* Subscribes to the `/hint_coordinates` and `/imu` topics
* Publishes markers in the `map` frame in RViz at the new coordinates received from `/hint_coordinates`
* Uses the current coordinates received from `/hint_coordinates` as a known landmark to correct the translational drift of the `odom` frame
* Uses the IMU's estimated orientation received from `/imu` to correct heading drift of the `odom` frame
* Publishes and broadcasts a new `map → odom` transform using translational and rotational corrections
* Tracks which coordinates have been visited to prevent circular discovery

### `Velocimeter`

* Subscribes to the `/imu` and `/odom` topics
* Integrates linear acceleration data received from `/imu` to display current linear velocity in the X, Y, and Z direction
* Displays current angular velocity data received from `/imu`
* Uses data from `/odom` to determine when the robot is stopped and reset the velocity measurements to 0

---

### Custom Interfaces

#### `HintCoordinates.msg`

Contains the coordinates of the next colored circle in the series and the coordinates of the current colored circle the robot is on top of.

```text
float64 next_hint_x
float64 next_hint_y
float64 next_hint_z
float64 current_hint_x
float64 current_hint_y
float64 current_hint_z
```

---

## ROS Graph

<img width="1355" height="673" alt="Screenshot 2026-12-03 at 5 25 35 PM" src="https://github.com/user-attachments/assets/9c2f9bd6-707e-414c-b627-3abdf32ce7da" />

---

## TF Tree

<img width="1128" height="687" alt="Screenshot 2026-12-03 at 5 28 26 PM" src="https://github.com/user-attachments/assets/3790bc06-9c90-422b-ab6d-37d360403bb4" />

### TF Hierarchy

```text
map
└── odom
    └── base_footprint
        └── base_link
            ├── left_wheel_base_link
            │   └── left_wheel_link
            ├── right_wheel_base_link
            │   └── right_wheel_link
            ├── caster_wheel_base_link
            │   └── caster_wheel_link
            ├── camera_link
            │   └── camera_link_optical
            ├── imu_sensor_housing_link
            └── lidar_housing_link
```

---

## Robot Model

<img width="366" height="255" alt="Screenshot 2026-12-03 at 5 33 47 PM" src="https://github.com/user-attachments/assets/22c26e85-eae8-4da1-b14d-c4b998c46bf2" />

### Sensors

| Sensor | Update Rate | ROS Topic |
|---|---:|---|
| IMU | 100 Hz | `/imu` |
| RGB Camera | 30 Hz | `/camera/image_raw` |
| 2D LiDAR | 10 Hz | `/scan` |
| Wheel Odometry | 50 Hz | `/odom` |

---

## Gazebo Simulation World

<img width="1373" height="832" alt="Screenshot 2026-12-03 at 5 32 53 PM" src="https://github.com/user-attachments/assets/c2261d93-c658-40ce-8648-e4c4b7b8e71a" />

---

## Building and Running

### Prerequisites

```text
Ubuntu: 26.04
ROS 2: lyrical
Gazebo: Jetty
Python3
C++20
```

### Clone the Repository and move to project directory

```bash
git clone https://github.com/CasonKChance/Robotics_Portfolio/
cd Robotics_Portfolio && cd project_7_treasure_hunting_robot
```

### Source the Workspace

```bash
source /opt/ros/lyrical/setup.bash
```

### Install Dependencies

```bash
rosdep install --from-paths src --ignore-src -y
```

### Build the project
```bash
colcon build
```

### Source the project
In a separate tab:
```bash
source install/setup.bash
```

### Launch the Simulation
```bash
ros2 launch project_7_treasure_hunting_robot treasure_hunting.launch.py
```

### Controls

Focus the RobotController window to control the robot with the following keys:

| Key | Action |
|---|---|
| ↑ | Forward |
| ↓ | Reverse |
| ← | Rotate left |
| → | Rotate right |

### Launch Arguments

The `launch_gz_gui` argument will launch the simulation with the Gazebo GUI as opposed to the default where only the Gazebo server is launched.

```bash
ros2 launch project_7_treasure_hunting_robot treasure_hunting.launch.py launch_gz_gui:=true
```

---

## Project Structure

```text
project_7_treasure_hunting_robot/
├── README.md
└── src/
    ├── project_7_treasure_hunting_robot/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── LICENSE
    │   │
    │   ├── assets/
    │   │   └── arial.ttf
    │   │
    │   ├── config/
    │   │   └── bridge.yaml
    │   │
    │   ├── include/
    │   │   └── project_7_treasure_hunting_robot/
    │   │       ├── CoordinatesProcessor.h
    │   │       ├── RobotController.h
    │   │       └── Velocimeter.h
    │   │
    │   ├── launch/
    │   │   └── treasure_hunting.launch.py
    │   │
    │   ├── models/
    │   │   ├── components.xacro
    │   │   ├── differential_drive_robot.urdf.xacro
    │   │   ├── properties.xacro
    │   │   └── treasure_hunting_world.sdf
    │   │
    │   ├── rviz/
    │   │   └── differential_drive_robot.rviz
    │   │
    │   └── src/
    │       ├── CoordinatesProcessor.cpp
    │       ├── CoordinatesProcessorMain.cpp
    │       ├── ImageDecoder.py
    │       ├── RobotController.cpp
    │       ├── RobotControllerMain.cpp
    │       ├── Velocimeter.cpp
    │       └── VelocimeterMain.cpp
    │
    └── project_7_treasure_hunting_robot_interfaces/
        ├── CMakeLists.txt
        ├── package.xml
        ├── LICENSE
        │
        └── msg/
            └── HintCoordinates.msg
```

## Limitations and Future Improvements

- The robot's camera and image decoding process is sensitive to lighting conditions which may not always be ideal
- The robot uses idealized sensor measurements where the real world would have noisy measurements
- The association between the color of the circle and the coordinates produced are hard-coded rather than derived
- When updating the translational odometry drift, the robot uses the location of the center of the hint circle rather than the robots actual position, creating slight inaccuracies
- The robot must be manually controlled rather than being able to move around autonomously
- Odometry drift correction is far from perfect and the robot frequently and progressively become misaligned. In future projects I will fuse odometry, IMU, and wheel encoder data to create more accurate localization
  
## Technologies

- C++20
- Python
- ROS 2
- rclcpp
- rclpy
- Gazebo
- RViz2
- TF2
- URDF / Xacro
- SDFormat
- OpenCV
- CvBridge
- NumPy
- SDL2 / SDL2_ttf
- CMake / ament_cmake
- colcon
