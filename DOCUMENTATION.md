# moveo_ros — Complete Documentation

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Architecture](#2-architecture)
3. [Prerequisites](#3-prerequisites)
4. [Installation](#4-installation)
5. [Package Descriptions](#5-package-descriptions)
   - [moveo_urdf](#moveo_urdf)
   - [moveo_moveit_config](#moveo_moveit_config)
   - [moveo_moveit](#moveo_moveit)
   - [object_detector_app](#object_detector_app)
6. [Usage Guide](#6-usage-guide)
   - [Simulation Only](#61-simulation-only)
   - [Real Robot Control](#62-real-robot-control)
   - [Object-Specific Pick and Place](#63-object-specific-pick-and-place)
7. [ROS API Reference](#7-ros-api-reference)
8. [Configuration Reference](#8-configuration-reference)
9. [Hardware Setup](#9-hardware-setup)
10. [Arduino Firmware](#10-arduino-firmware)
11. [Troubleshooting](#11-troubleshooting)

---

## 1. Project Overview

**moveo_ros** is a ROS package suite for planning and executing motion trajectories on the [BCN3D Moveo](https://github.com/BCN3D/BCN3D-Moveo) open-source robotic arm. It integrates the MoveIt! motion planning framework with RVIZ visualization, Arduino-based stepper motor control, and an optional real-time object detection pipeline for automated pick-and-place operations.

**Capabilities:**

- Interactive motion planning and trajectory execution via MoveIt! and RVIZ
- Simulation-to-hardware sync: planned trajectories are automatically mirrored to real stepper motors
- Real-time object detection using TensorFlow and OpenCV
- Object-specific automated pick-and-place sequences

**Tested on:** ROS Kinetic, Ubuntu 16.04

---

## 2. Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                         User / RVIZ                             │
│           (Interactive marker / Goal state selection)           │
└────────────────────────┬────────────────────────────────────────┘
                         │ trajectory
                         ▼
┌─────────────────────────────────────────────────────────────────┐
│               MoveIt! (move_group node)                         │
│     OMPL planners → fake_controller_joint_states topic          │
└────────────────────────┬────────────────────────────────────────┘
                         │ joint angles (radians)
                         ▼
┌─────────────────────────────────────────────────────────────────┐
│            moveit_convert node (C++)                            │
│     Converts joint angles → accumulated stepper motor steps     │
│                  Publishes /joint_steps                         │
└────────────────────────┬────────────────────────────────────────┘
                         │ ArmJointState (6× Int16 steps)
                         ▼
┌─────────────────────────────────────────────────────────────────┐
│          rosserial ↔ Arduino MEGA 2560 (RAMPS 1.4)             │
│             AccelStepper library drives motors                  │
└─────────────────────────────────────────────────────────────────┘

Optional object detection pipeline:
┌─────────────────────────────┐      ZMQ      ┌──────────────────────┐
│  object_detection_multi-    │ ────────────► │ moveo_objrec_        │
│  threading.py (Python 3 +   │               │ publisher.py (ROS)   │
│  TensorFlow + OpenCV)       │               │ publishes /joint_    │
└─────────────────────────────┘               │ steps directly       │
                                              └──────────────────────┘
```

### Data Flow Summary

| Step | Source | Topic / Interface | Destination |
|------|--------|-------------------|-------------|
| 1 | RVIZ / user | Interactive marker | MoveIt! |
| 2 | MoveIt! | `/move_group/fake_controller_joint_states` | `moveit_convert` |
| 3 | `moveit_convert` | `/joint_steps` (`ArmJointState`) | Arduino via rosserial |
| 4 | Arduino | `/joint_steps_feedback` | Debug/monitoring |
| 5 | Arduino | `/gripper_angle` (subscribed) | Gripper servo |

---

## 3. Prerequisites

### ROS and System

| Requirement | Version / Notes |
|-------------|-----------------|
| Ubuntu | 16.04 (Xenial) |
| ROS | Kinetic |
| catkin | Standard catkin workspace |

### ROS Packages

```bash
sudo apt-get install \
  ros-kinetic-moveit \
  ros-kinetic-moveit-visual-tools \
  ros-kinetic-joint-state-publisher-gui \
  ros-kinetic-robot-state-publisher \
  ros-kinetic-rosserial-python \
  ros-kinetic-rosserial-arduino
```

### Arduino

- [AccelStepper Library](http://www.airspayce.com/mikem/arduino/AccelStepper/AccelStepper-1.57.zip)
- `ros_lib` — generated via rosserial (see [Installation](#4-installation))

### Python (Object Detection, optional)

```
tensorflow >= 1.2
opencv-python == 3.x
pyzmq
msgpack-python
pyttsx  (or espeak system package)
```

A conda `environment.yml` is provided in `object_detector_app/`.

---

## 4. Installation

### 1. Clone into your catkin workspace

```bash
cd ~/catkin_ws/src
git clone https://github.com/jesseweisberg/moveo_ros.git
```

### 2. Build the workspace

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 3. Generate ros_lib for Arduino (required for real robot)

Every time you introduce or modify a custom ROS message, regenerate `ros_lib`:

```bash
cd <Arduino sketchbook>/libraries
rm -rf ros_lib
rosrun rosserial_arduino make_libraries.py .
```

> If `ros_lib` already exists, you **must** delete and regenerate it, otherwise
> you will get `ArmJointState.h: No such file or directory`.

### 4. Upload Arduino firmware

Open `moveo_moveit/moveo_moveit_arduino/moveo_moveit_arduino.ino` in the Arduino IDE and upload to your Arduino MEGA 2560.

### 5. (Optional) Set up object detection environment

```bash
cd object_detector_app
conda env create -f environment.yml
conda activate <env-name>
```

---

## 5. Package Descriptions

### moveo_urdf

**Purpose:** Provides the robot description (URDF) for the BCN3D Moveo arm.

```
moveo_urdf/
├── urdf/
│   ├── moveo_urdf.urdf        # Primary robot description
│   ├── moveo_urdf_new.urdf    # Updated variant
│   └── moveo_urdf_og.urdf     # Original baseline
├── meshes/                    # STL collision/visual meshes for each link
├── config/
│   └── joint_names_move_urdf.yaml
└── launch/
    ├── display.launch         # RVIZ-only visualization
    └── gazebo.launch          # Gazebo physics simulation
```

**Robot kinematic chain:**

| Link | Joint | Type | Description |
|------|-------|------|-------------|
| base_link | — | fixed | Mounting base |
| Link_1 | Joint_1 | revolute | Base rotation (yaw) |
| Link_2 | Joint_2 | revolute | Shoulder pitch |
| Link_3 | Joint_3 | revolute | Elbow pitch |
| Link_4 | Joint_4 | revolute | Wrist pitch |
| Link_5 | Joint_5 | revolute | Wrist roll |
| Gripper links | Idol/Servo gear joints | prismatic | Parallel gripper fingers |

**Launch files:**

| File | Command | Description |
|------|---------|-------------|
| `display.launch` | `roslaunch moveo_urdf display.launch` | RVIZ with joint slider GUI |
| `gazebo.launch` | `roslaunch moveo_urdf gazebo.launch` | Gazebo physics simulator |

---

### moveo_moveit_config

**Purpose:** MoveIt! configuration generated by the MoveIt! Setup Assistant for the Moveo arm.

```
moveo_moveit_config/
├── config/
│   ├── moveo_urdf.srdf        # Semantic robot description
│   ├── kinematics.yaml        # IK solver settings
│   ├── joint_limits.yaml      # Velocity/acceleration limits
│   ├── ompl_planning.yaml     # Motion planner configurations
│   └── fake_controllers.yaml  # Simulation controller definitions
└── launch/
    ├── demo.launch             # Main entry point
    ├── move_group.launch       # MoveIt! action server
    ├── planning_context.launch # Loads URDF/SRDF to parameter server
    └── moveit_rviz.launch      # RVIZ with MoveIt! plugin
```

**Planning groups defined in SRDF:**

| Group | Joints | End Effector |
|-------|--------|--------------|
| `arm` | Joint_1 – Joint_5 | `gripper_ee` (parent: Link_5) |
| `gripper` | Idol gear joint, Servo gear joint | — |

**Predefined robot states:**

| State | Description |
|-------|-------------|
| `Upright` | Arm fully vertical — use this as the home/zero position |

---

### moveo_moveit

**Purpose:** Core nodes that bridge MoveIt! simulation with real hardware.

```
moveo_moveit/
├── msg/
│   └── ArmJointState.msg          # Custom message: 6× Int16 joint positions
├── src/
│   ├── moveit_convert.cpp         # Joint-angle → motor-step converter node
│   └── move_group_interface_coor_1.cpp  # Hardcoded trajectory example
├── scripts/
│   └── moveo_objrec_publisher.py  # Object detection → /joint_steps bridge
└── moveo_moveit_arduino/
    ├── moveo_moveit_arduino.ino   # Arduino firmware (MEGA 2560 + RAMPS 1.4)
    └── MultiStepperTest/          # Utility sketch to measure steps/revolution
```

#### moveit_convert.cpp

Converts joint angles from the MoveIt! fake controller into accumulated stepper motor step counts and publishes them to the Arduino.

- **Subscribes:** `/move_group/fake_controller_joint_states` (`sensor_msgs/JointState`)
- **Publishes:** `/joint_steps` (`moveo_moveit/ArmJointState`) at ~20 Hz
- **Key parameter:** `stepsPerRevolution[]` array — set this to the microsteps/revolution for each motor

```cpp
// Example: set your motor's microsteps/revolution values here
int stepsPerRevolution[] = {32800, 18000, 72000, 3280, 14400, 0};
//                           J1      J2     J3     J4    J5    (J6 unused)
```

> Run `MultiStepperTest.ino` to experimentally determine your motor's microsteps/revolution if unknown.

#### move_group_interface_coor_1.cpp

Example node demonstrating programmatic use of the MoveIt! C++ API.

- Plans and executes trajectories to hardcoded end-effector poses
- Reads and prints the current end-effector pose
- Useful as a starting point for writing your own motion sequences

#### moveo_objrec_publisher.py

Bridges the Python 3 object detection process (ZMQ) with the ROS ecosystem.

- **Receives:** detected object labels via ZMQ socket
- **Publishes:** `/joint_steps` with predefined pick-and-place step sequences

**Predefined object behaviors:**

| Object | Gripper Angle | Pick Action | Place Action |
|--------|--------------|-------------|--------------|
| Apple | 50° | Move down, grip | Move laterally left (−4600 steps on J1) |
| Banana | 70° | Move down, grip | Move laterally right (+4600 steps on J1) |

---

### object_detector_app

**Purpose:** Real-time object detection using TensorFlow Object Detection API, sending results to ROS via ZMQ.

- Model: SSD MobileNet v1 pretrained on COCO dataset
- Multi-threaded pipeline for real-time performance
- Communicates with `moveo_objrec_publisher.py` via ZMQ + msgpack

**Run the detector:**

```bash
python object_detection_multithreading.py \
  --source=0 \       # Camera device index
  --width=480 \      # Frame width
  --height=360 \     # Frame height
  --num-workers=2 \  # Worker threads
  --queue-size=5     # Frame queue size
```

---

## 6. Usage Guide

### 6.1 Simulation Only

Run the full MoveIt! demo in RVIZ:

```bash
roslaunch moveo_moveit_config demo.launch
```

1. Wait for RVIZ to load.
2. In the **MotionPlanning** panel (bottom-left), check **"Allow Approximate IK Solutions"**.
3. Click the **Planning** tab.
4. Drag the light-blue interactive marker (end-effector) to a goal pose, **or** select a predefined goal from **"Select Goal State"**.
5. Click **"Plan and Execute"** to plan and run the trajectory.

---

### 6.2 Real Robot Control

Sync simulation trajectories to real stepper motors.

**Terminal 1 — Start simulation:**

```bash
roslaunch moveo_moveit_config demo.launch
```

**Terminal 2 — Connect to Arduino:**

```bash
rosrun rosserial_python serial_node.py /dev/ttyUSB0
```

> Replace `/dev/ttyUSB0` with your actual serial port (check `ls /dev/ttyUSB*`).

**Terminal 3 — Start joint converter:**

```bash
rosrun moveo_moveit moveit_convert
```

**Terminal 4 — Control the gripper:**

```bash
rostopic pub gripper_angle std_msgs/UInt16 <angle>
# angle: 0 = fully open, 180 = fully closed
```

> **Important:** Before running, ensure the physical robot and RVIZ simulation are at the **same starting position**. In RVIZ, select **"Upright"** from "Select Goal State" to set the zero/home position.

Now any trajectory planned and executed in simulation will be mirrored on the real robot.

---

### 6.3 Object-Specific Pick and Place

Automate pick-and-place based on real-time object detection.

**Terminal 1 — Start roscore:**

```bash
roscore
```

**Terminal 2 — Connect to Arduino:**

```bash
rosrun rosserial_python serial_node.py /dev/ttyUSB0
```

**Terminal 3 — Start object detection (Python 3 environment):**

```bash
conda activate <env-name>
python object_detector_app/object_detection_multithreading.py --source=0
```

**Terminal 4 — Start ROS bridge:**

```bash
rosrun moveo_moveit moveo_objrec_publisher.py
```

When an apple or banana is detected in the camera frame, the arm will automatically execute the corresponding pick-and-place sequence.

---

## 7. ROS API Reference

### Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/move_group/fake_controller_joint_states` | `sensor_msgs/JointState` | Published by MoveIt! | Simulated joint angles in radians |
| `/joint_steps` | `moveo_moveit/ArmJointState` | Published by `moveit_convert` / `moveo_objrec_publisher` | Accumulated motor step commands |
| `/joint_steps_feedback` | `moveo_moveit/ArmJointState` | Published by Arduino | Echo of received steps (for verification) |
| `/gripper_angle` | `std_msgs/UInt16` | Subscribe (Arduino) | Gripper open/close angle (0–180°) |

### Custom Messages

**`moveo_moveit/ArmJointState`**

```
int16 position1   # Joint 1 (base rotation) step count
int16 position2   # Joint 2 (shoulder) step count
int16 position3   # Joint 3 (elbow) step count
int16 position4   # Joint 4 (wrist pitch) step count
int16 position5   # Joint 5 (wrist roll) step count
int16 position6   # Unused (reserved)
```

### Manually Command the Robot

Move individual joints from the command line (steps relative to home):

```bash
rostopic pub joint_steps moveo_moveit/ArmJointState \
  '{position1: 0, position2: 500, position3: -200, position4: 0, position5: 0, position6: 0}'
```

### Useful Diagnostic Commands

```bash
rostopic list                       # List all active topics
rostopic echo /joint_steps          # View step commands being sent
rostopic echo /joint_steps_feedback # Verify Arduino is receiving
rostopic echo /gripper_angle        # Check gripper command
```

---

## 8. Configuration Reference

### kinematics.yaml

```yaml
arm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.005
  kinematics_solver_attempts: 3
```

Increase `kinematics_solver_timeout` if IK solutions fail to find results for complex poses.

### joint_limits.yaml

```yaml
joint_limits:
  Joint_1:
    has_velocity_limits: true
    max_velocity: 1.0       # rad/s
    has_acceleration_limits: false
  # Joint_2 through Joint_5: same structure
```

Reduce `max_velocity` for smoother, slower motion on the real robot.

### Motor Steps Configuration (moveit_convert.cpp)

Edit the `stepsPerRevolution` array to match your motors:

```cpp
int stepsPerRevolution[] = {32800, 18000, 72000, 3280, 14400, 0};
//                           J1      J2     J3     J4    J5    (unused)
```

Use `MultiStepperTest.ino` to measure your specific motor values experimentally.

---

## 9. Hardware Setup

### Required Components

| Component | Specification |
|-----------|---------------|
| Microcontroller | Arduino MEGA 2560 |
| Motor driver board | RAMPS 1.4 |
| Motors | 5× stepper motors (arm) + 1–2× gripper |
| Power supply | 12V for RAMPS |
| Camera (optional) | USB webcam (for object detection) |

### Pin Layout

Configure motor driver pin assignments in `moveo_moveit_arduino.ino` to match your RAMPS 1.4 wiring. The default layout follows the standard RAMPS 1.4 pinout for MEGA 2560.

Refer to `aerial_robot_sketch.png` in the repository root for the wiring schematic.

### RAMPS 1.4 Motor Connections

Typical mapping (verify against your wiring):

| RAMPS Port | Robot Joint |
|------------|-------------|
| X | Joint_1 (base) |
| Y | Joint_2 (shoulder) |
| Z | Joint_3 (elbow) |
| E0 | Joint_4 (wrist pitch) |
| E1 | Joint_5 (wrist roll) |

---

## 10. Arduino Firmware

### moveo_moveit_arduino.ino

**Board:** Arduino MEGA 2560
**Libraries required:** AccelStepper, ros_lib (with `ArmJointState`)

**Subscribed topics (via rosserial):**

| Topic | Type | Action |
|-------|------|--------|
| `/joint_steps` | `moveo_moveit/ArmJointState` | Commands each stepper to the specified absolute step position |
| `/gripper_angle` | `std_msgs/UInt16` | Sets gripper servo angle |

**Published topics:**

| Topic | Type | Description |
|-------|------|-------------|
| `/joint_steps_feedback` | `moveo_moveit/ArmJointState` | Echoes received step commands back for verification |

### MultiStepperTest.ino

Utility sketch to manually drive motors and measure steps per revolution. Use this when setting up a new motor to determine the correct `stepsPerRevolution` value.

---

## 11. Troubleshooting

### Arduino: `ArmJointState.h: No such file or directory`

```bash
cd <Arduino sketchbook>/libraries
rm -rf ros_lib
rosrun rosserial_arduino make_libraries.py .
```

See also:
- http://wiki.ros.org/rosserial_arduino/Tutorials/Arduino%20IDE%20Setup (Section 2.2)
- http://wiki.ros.org/rosserial/Tutorials/Adding%20Other%20Messages

---

### Expected Topics After Full Startup

After completing all terminals in [Section 6.2](#62-real-robot-control), these topics should appear in `rostopic list`:

| Topic | Status |
|-------|--------|
| `/joint_steps` | ✓ Published by `moveit_convert` |
| `/joint_steps_feedback` | ✓ Published by Arduino |
| `/gripper_angle` | ✓ Active when you publish to it |

If a topic is missing, check that the corresponding node/terminal is running without errors.

---

### Robot and Simulation Out of Sync

**Symptom:** Physical robot jumps to an unexpected position when `moveit_convert` starts.

**Fix:** Before starting `moveit_convert`, ensure both the physical robot and RVIZ are at the **Upright** (home) position:
1. In RVIZ → MotionPlanning panel → Planning tab → Select Goal State → choose **Upright**
2. Click "Plan and Execute"
3. Physically move the robot to match the Upright pose
4. Then start `moveit_convert`

---

### Serial Port Permission Denied

```bash
sudo chmod 666 /dev/ttyUSB0
# Or add your user to the dialout group (requires logout):
sudo usermod -a -G dialout $USER
```

---

### IK Solutions Not Found

In RVIZ's MotionPlanning panel, check **"Allow Approximate IK Solutions"** to enable approximate solutions for poses that are near (but not exactly at) a valid configuration.

---

### Object Detection Not Triggering Pick and Place

1. Confirm the ZMQ port in `object_detection_multithreading.py` and `moveo_objrec_publisher.py` match.
2. Verify detected object labels match exactly the strings checked in `moveo_objrec_publisher.py` (`"apple"`, `"banana"`).
3. Check that `roscore` is running before starting the publisher script.

---

## Related Resources

- [BCN3D Moveo GitHub](https://github.com/BCN3D/BCN3D-Moveo) — Original robot design files
- [MoveIt! Documentation](http://moveit.ros.org/) — Motion planning framework
- [rosserial Arduino Tutorial](http://wiki.ros.org/rosserial_arduino/Tutorials/Arduino%20IDE%20Setup) — Arduino ROS communication
- [AccelStepper Library](http://www.airspayce.com/mikem/arduino/AccelStepper/) — Stepper motor control
- [TensorFlow Object Detection API](https://github.com/tensorflow/models/tree/master/research/object_detection) — Detection pipeline
- [Video Demo — Basic](https://youtu.be/2RcTTqs17O8)
- [Video Demo — Object Pick and Place](https://youtu.be/kkUbyFa2MWc)
