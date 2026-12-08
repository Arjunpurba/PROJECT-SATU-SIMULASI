# PROJECT-SATU-SIMULASI
Manual Book: Autonomous Robot Simulation (ROS 2 Jazzy)
# 🤖 Autonomous Robot Simulation using ROS 2 Jazzy

\<p align="center">   \<b>Autonomous Differential Drive Robot with Waypoint Navigation and Computer Vision\</b> \</p>

\<p align="center">   \<img src="media/simulation.png" width="750" alt="Autonomous Robot Simulation"> \</p>

\<p align="center">   \<img src="[https://img.shields.io/badge/ROS_2-Jazzy-blue](https://img.shields.io/badge/ROS_2-Jazzy-blue)">   \<img src="[https://img.shields.io/badge/Ubuntu-24.04-orange](https://img.shields.io/badge/Ubuntu-24.04-orange)">   \<img src="[https://img.shields.io/badge/Gazebo-Sim-green](https://img.shields.io/badge/Gazebo-Sim-green)">   \<img src="[https://img.shields.io/badge/OpenCV-Computer_Vision-red](https://img.shields.io/badge/OpenCV-Computer_Vision-red)">   \<img src="[https://img.shields.io/badge/Robot-Differential_Drive-purple](https://img.shields.io/badge/Robot-Differential_Drive-purple)"> \</p>

## 📌 Overview

This project presents an autonomous differential drive robot simulation developed using **ROS 2 Jazzy**, **Gazebo Sim**, **RViz2**, and **OpenCV**.

The system integrates robot modeling, manual waypoint mapping, autonomous navigation, and computer vision-based object detection.

The robot operates in a simulated environment, follows predefined waypoints, detects colored objects, and automatically captures images of designated target objects.

The main objective is to develop and demonstrate an integrated autonomous robotic system within a virtual environment.

---

## ✨ Key Features

### 1. Robot Simulation

- Differential drive robot model.
- 3D robot visualization.
- Simulated environment and track.
- Gazebo Sim integration.

### 2. Waypoint Mapping

- Manual robot control using keyboard teleoperation.
- Automatic robot position recording.
- Waypoint coordinate generation.
- Waypoint configuration using YAML.

### 3. Autonomous Navigation

- Automatic waypoint tracking.
- Robot pose estimation.
- Differential drive motion control.
- Planned path visualization.

### 4. Computer Vision

The vision system recognizes two categories of objects:

| Object        | Color          | Function                                     |
| ------------- | -------------- | -------------------------------------------- |
| Target Blocks | Blue and Green | Object detection and automatic image capture |
| Guide Balls   | Red and Green  | Visual guidance and robot path centering     |

### 5. Automatic Object Capture

When a blue or green target block is detected, the system automatically captures and saves a cropped image.

Captured images are stored in:

```text
captures/
├── blue_block_*.jpg
└── green_block_*.jpg
```

Guide balls are not captured. They are used for visual guidance and 3D marker visualization.

### 6. RViz Visualization

The system provides visualization of:

- Robot model and TF.
- Robot position and odometry.
- Planned navigation path.
- Active waypoint target.
- Waypoint status markers.
- Detected 3D guide ball markers.

---

## 🛠️ Technologies

| Technology   | Purpose                 |
| ------------ | ----------------------- |
| ROS 2 Jazzy  | Robot Operating System  |
| Gazebo Sim   | Robot simulation        |
| RViz2        | Robot visualization     |
| OpenCV       | Image processing        |
| Python       | Application development |
| URDF / Xacro | Robot modeling          |
| YAML         | System configuration    |
| Colcon       | Workspace building      |

---

## 📂 Project Structure

```text
ros2_ws2/
│
├── src/
│   ├── robot_description/
│   ├── robot_navigation/
│   └── robot_vision/
│
├── captures/
│
├── build/
├── install/
└── log/
```

### Main Packages

| Package             | Description                                                      |
| ------------------- | ---------------------------------------------------------------- |
| `robot_description` | Robot model, 3D meshes, and simulation environment               |
| `robot_navigation`  | Motion control, waypoint mapping, and autonomous navigation      |
| `robot_vision`      | Camera image processing, object detection, and automatic capture |

---

## ⚙️ Requirements

Before running this project, make sure the following software is installed:

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Sim
- RViz2
- OpenCV
- Colcon
- Teleop Twist Keyboard

---

## 🚀 Installation

### 1. Clone the Repository

```bash
git clone https://github.com/YOUR_USERNAME/autonomous-robot-simulation-ros2.git
```

### 2. Navigate to the Workspace

```bash
cd ~/Documents/ros2_ws2
```

Make sure the ROS 2 packages are placed inside the workspace `src` directory.

### 3. Build the Workspace

```bash
colcon build --symlink-install
```

### 4. Source the Environment

```bash
source install/setup.bash
```

---

## 🎮 How to Run

### A. Waypoint Mapping

Waypoint mapping allows the user to manually drive the robot and record its position.

**Terminal 1 – Launch Simulation**

```bash
source install/setup.bash

ros2 launch robot_navigation mapping.launch.py
```

**Terminal 2 – Manual Robot Control**

```bash
source install/setup.bash

ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
-p stamped:=true \
-p frame_id:=base_footprint \
-p use_sim_time:=true \
-r cmd_vel:=/diff_drive_controller/cmd_vel
```

**Terminal 3 – Waypoint Recorder**

```bash
source install/setup.bash

ros2 run robot_navigation waypoint_mapping
```

Waypoint controls:

| Key | Function                      |
| --- | ----------------------------- |
| `q` | Record current robot position |
| `e` | Finish waypoint recording     |

Save the generated waypoint coordinates into:

```text
robot_navigation/config/waypoints.yaml
```

### B. Autonomous Navigation

After recording the waypoints, launch the complete autonomous system:

```bash
source install/setup.bash

ros2 launch robot_navigation robot.launch.py
```

This command launches:

- Gazebo simulation.
- Differential drive controller.
- Robot pose estimation.
- Autonomous waypoint navigation.
- Computer vision processing.
- Automatic target block capture.
- RViz2 visualization.

### C. Lightweight Simulation

To run the simulation without RViz2:

```bash
ros2 launch robot_navigation robot.launch.py use_rviz:=false
```

---

## 📡 Important ROS 2 Topics

| Topic                            | Description                    |
| -------------------------------- | ------------------------------ |
| `/diff_drive_controller/cmd_vel` | Robot velocity commands        |
| `/camera/image_raw`              | Raw camera image               |
| `/vision/image_debug`            | Camera detection visualization |
| `/vision/ball_markers`           | 3D guide ball markers          |
| `/robot_description`             | Robot description              |
| `/tf`                            | Coordinate transformations     |
| `/robot_pose`                    | Robot position                 |
| `/odom`                          | Odometry data                  |
| `/planned_path`                  | Planned navigation route       |
| `/target_path`                   | Current target path            |
| `/waypoint_markers`              | Waypoint status visualization  |

---

## 📸 Simulation Results

Add your actual simulation screenshots below.

### Gazebo Simulation



### Robot Model



### RViz Visualization



### Simulation Demo

Add your demonstration video to the `media/` directory and provide its GitHub link here.

---

## 📖 Documentation

For detailed installation instructions, configuration, waypoint mapping, autonomous navigation, and troubleshooting, see:

[**Autonomous Robot Simulation Manual**](docs/manual_book.pdf)

---

## 🔧 Troubleshooting

**1. Package not found**

Make sure the workspace has been sourced:

```bash
source install/setup.bash
```

**2. Robot does not respond to keyboard commands**

Make sure the terminal running `teleop_twist_keyboard` is active and focused.

**3. Simulation performance is slow**

Disable RViz2:

```bash
ros2 launch robot_navigation robot.launch.py use_rviz:=false
```

**4. Captured images cannot be found**

Check the `captures/` directory in the workspace root.

---

## 🎯 Future Development

Potential future improvements include:

- More advanced object recognition.
- Improved navigation accuracy.
- Real-time robot monitoring dashboard.
- Integration with physical differential drive robots.
- Enhanced autonomous obstacle avoidance.

---

## 👨‍💻 Author

**Your Name**

Autonomous Robotics | ROS 2 | Computer Vision | Robot Simulation

GitHub: [https://github.com/YOUR_USERNAME](https://github.com/YOUR_USERNAME)

---

## 📄 License

Add your chosen open-source license here after deciding the distribution and reuse permissions for this project.

---

\<p align="center">
&#x20; \<b>Autonomous Robotics Development with ROS 2 🚀\</b>
\</p>
