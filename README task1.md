# F1TENTH – Static Obstacle Challenge

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Challenge Requirements](#2-challenge-requirements)
3. [System Architecture](#3-system-architecture)
4. [Simulation Environment](#4-simulation-environment)
5. [Static Obstacle Configuration](#5-static-obstacle-configuration)
6. [Obstacle Avoidance Algorithm](#6-obstacle-avoidance-algorithm)
7. [Controller Implementation](#7-controller-implementation)
8. [Code Explanation](#8-code-explanation)
   - [8.1 Imported Libraries and ROS 2 Messages](#81-imported-libraries-and-ros-2-messages)
   - [8.2 LapTimer Class](#82-laptimer-class)
   - [8.3 DisparityController Class](#83-disparitycontroller-class)
   - [8.4 Controller Parameters](#84-controller-parameters)
   - [8.5 LiDAR Data Acquisition and Preprocessing](#85-lidar-data-acquisition-and-preprocessing)
   - [8.6 Disparity Extender Algorithm](#86-disparity-extender-algorithm)
   - [8.7 Free-Space Detection and Target Selection](#87-free-space-detection-and-target-selection)
   - [8.8 Steering Angle Calculation](#88-steering-angle-calculation)
   - [8.9 Adaptive Speed Planning](#89-adaptive-speed-planning)
   - [8.10 ROS 2 Watchdog and Safety Stop](#810-ros-2-watchdog-and-safety-stop)
   - [8.11 Lap Performance Dashboard](#811-lap-performance-dashboard)
   - [8.12 Main Function and Program Execution](#812-main-function-and-program-execution)
   - [8.13 Overall Control Flow](#813-overall-control-flow)
   - [8.14 Relationship to the Challenge](#814-relationship-to-the-challenge)
9. [Installation and Setup](#9-installation-and-setup)
10. [Execution Instructions](#10-execution-instructions)
11. [Testing and Performance Evaluation](#11-testing-and-performance-evaluation)
12. [ROS 2 Topics](#12-ros-2-topics)
13. [Results and Evidence](#13-results-and-evidence)
14. [Conclusion](#14-conclusion)

---

## 1. Project Overview

The Static Obstacle Challenge is part of the F1TENTH autonomous racing project.

The objective is to develop an autonomous driving controller capable of navigating a predefined race track containing five static obstacles.

The robot uses LiDAR measurements to detect nearby obstacles, identify available free-space regions, and calculate appropriate steering and speed commands.

The main goal is to complete **10 consecutive laps without colliding with any of the five static obstacles**.
<img width="2000" height="2000" alt="Sepang_map_obs" src="https://github.com/user-attachments/assets/ed3db384-97f4-45ae-b390-caabfbe204e2" />

### Project Objectives

- Add five static obstacles to the assigned race track.
- Detect obstacles using LiDAR measurements.
- Identify safe driving regions.
- Avoid collisions with static obstacles.
- Maintain stable steering and appropriate speed.
- Complete 10 consecutive laps without collision.

---

## 2. Challenge Requirements

| Requirement | Description |
|---|---|
| Track | Assigned F1TENTH race track |
| Obstacles | Five static obstacles |
| Obstacle Type | Stationary objects |
| Sensor | LiDAR |
| Control | Autonomous driving |
| Collision Avoidance | Avoid all five obstacles |
| Completion | 10 consecutive laps |
| Success Condition | Zero obstacle collisions |

### Success Criteria

A successful run must satisfy all the following conditions:

1. Five static obstacles are present in the simulation.
2. The vehicle operates autonomously.
3. The vehicle avoids all five obstacles.
4. The vehicle completes 10 consecutive laps.
5. No collision with a static obstacle occurs during the run.

---

## 3. System Architecture

The system consists of three main components.

### 3.1 F1TENTH Simulator

The simulator provides:

- Race track and map.
- Vehicle dynamics.
- Static obstacle placement.
- Virtual LiDAR sensor.
- Vehicle odometry.

### 3.2 ROS 2 Communication

ROS 2 connects the simulator to the autonomous controller.

The controller receives sensor information and sends driving commands through ROS 2 topics.

### 3.3 Autonomous Controller

The controller processes LiDAR data and calculates:

- Safe driving regions.
- Target steering direction.
- Appropriate vehicle speed.
- Steering and acceleration commands.

### System Workflow

```text
       F1TENTH Simulator
               |
               v
        LiDAR Sensor
               |
               v
       /scan (LaserScan)
               |
               v
     LiDAR Preprocessing
               |
               v
      Disparity Detection
               |
               v
      Obstacle Extension
               |
               v
       Free-Space Detection
               |
               v
       Steering Calculation
               |
               v
        Speed Calculation
               |
               v
       /drive (Ackermann)
               |
               v
        Vehicle Movement
               |
               v
          Lap Tracking
```

---

## 4. Simulation Environment

The project uses the F1TENTH Gym ROS simulator with ROS 2.

| Component | Configuration |
|---|---|
| Operating System | Ubuntu 22.04 LTS |
| ROS Distribution | ROS 2 Humble |
| Simulator | F1TENTH Gym ROS |
| Programming Language | Python 3 |
| Main Sensor | LiDAR |
| Sensor Message | `sensor_msgs/msg/LaserScan` |
| Odometry Message | `nav_msgs/msg/Odometry` |
| Driving Message | `ackermann_msgs/msg/AckermannDriveStamped` |

---

## 5. Static Obstacle Configuration

Five static obstacles are added to the assigned race track.

Each obstacle remains fixed throughout the simulation.

### Obstacle Configuration

| Obstacle | Position | Type | Movement |
|---|---|---|---|
| Obstacle 1 | Defined in simulator | Static | None |
| Obstacle 2 | Defined in simulator | Static | None |
| Obstacle 3 | Defined in simulator | Static | None |
| Obstacle 4 | Defined in simulator | Static | None |
| Obstacle 5 | Defined in simulator | Static | None |

The obstacle positions should be selected so that the vehicle must perform obstacle avoidance while remaining within the track boundaries.

### Important Considerations

- All five obstacles must be present in the simulation.
- Obstacles must remain stationary.
- Their positions must remain consistent between testing runs.
- The vehicle must avoid obstacles without leaving the drivable track.

---

## 6. Obstacle Avoidance Algorithm

The autonomous controller uses LiDAR-based reactive obstacle avoidance with the Disparity Extender method.

The general processing pipeline consists of the following stages.

### 6.1 LiDAR Data Acquisition

The controller subscribes to the LiDAR topic:

```text
/scan
```

The incoming `LaserScan` message contains distance measurements at different angles around the vehicle.

These measurements are used to identify nearby obstacles and available driving space.

### 6.2 LiDAR Preprocessing

Raw LiDAR measurements are processed before calculating the driving direction.

The preprocessing operations include:

- Handling invalid measurements.
- Limiting sensor ranges.
- Selecting the forward field of view.
- Preparing measurements for obstacle detection.

### 6.3 Disparity Detection

The controller calculates the difference between adjacent LiDAR measurements.

A significant difference indicates a possible obstacle boundary.

### 6.4 Disparity Extension

Detected obstacle regions are extended according to the vehicle's half-width and safety margin.

This reduces the risk of selecting a gap that is too narrow for the vehicle.

### 6.5 Free-Space Detection

After obstacle extension, the controller searches for the farthest available opening.

A target direction is selected from the continuous region around the maximum smoothed LiDAR distance.

### 6.6 Steering Control

The selected target angle is converted into a steering command.

The steering angle is limited and smoothed to reduce sudden changes.

### 6.7 Adaptive Speed Control

The controller calculates several speed limits based on:

- Maximum configured speed.
- Estimated path curvature.
- Available free-space distance.
- Forward obstacle distance.
- Steering angle.

The lowest calculated speed limit is selected as the commanded speed.

---

## 7. Controller Implementation

The controller is implemented in Python using ROS 2.

The main class is `DisparityController`, which handles sensor communication, obstacle avoidance, steering control, speed planning, and lap tracking.

### Main Components

| Component | Responsibility |
|---|---|
| ROS 2 Initialization | Initializes the controller node |
| Parameter Configuration | Defines driving and safety parameters |
| LiDAR Callback | Receives and processes LiDAR measurements |
| Odometry Callback | Receives vehicle position and velocity |
| Disparity Extender | Expands detected obstacle regions |
| Gap Detection | Finds available free-space regions |
| Steering Control | Calculates steering commands |
| Speed Planning | Determines an appropriate vehicle speed |
| LapTimer | Detects completed laps |
| Performance Dashboard | Displays lap-time and speed statistics |
| Watchdog | Stops the vehicle when LiDAR data becomes outdated |

---
## 8. Code Explanation

The controller consists of three main parts: `LapTimer`, `DisparityController`, and `main()`.

### 8.1 LapTimer Class

The `LapTimer` class tracks the vehicle's completed laps using odometry data.

- `__init__()`: Initializes lap-tracking parameters and the starting position.
- `line_coords()`: Calculates the vehicle's position relative to the virtual start/finish line.
- `update()`: Detects when the vehicle completes a lap and records its lap time, maximum speed, and minimum speed.
- `_reset_stats()`: Resets speed statistics for the next lap.

### 8.2 DisparityController Class

This is the main ROS 2 node responsible for autonomous driving.

Its main functions are:

- `__init__()`: Initializes parameters, LiDAR and odometry subscribers, the drive publisher, and the watchdog timer.
- `scan_cb()`: Processes LiDAR data, detects obstacles, expands obstacle regions, finds the largest free space, and calculates steering and speed.
- `odom_cb()`: Receives vehicle position and speed information and updates the lap timer.
- `publish_drive()`: Publishes speed and steering commands to `/drive`.
- `watchdog()`: Stops the vehicle when LiDAR data is missing or outdated.
- `report_lap()`: Displays lap time and speed statistics after each completed lap.
- `print_summary()`: Displays the final lap results, fastest lap, and average lap time.

### 8.3 Obstacle Avoidance and Speed Control

The controller uses the following steps:

1. **LiDAR Preprocessing:** Filters invalid measurements and selects the forward field of view.
2. **Disparity Extender:** Expands obstacle regions based on vehicle width and safety margin.
3. **Gap Detection:** Finds the largest available free-space region.
4. **Steering Control:** Calculates the steering angle toward the selected free space and smooths steering changes.
5. **Adaptive Speed Control:** Adjusts speed according to cornering, obstacle distance, and steering angle.

### 8.4 Main Function

The `main()` function initializes ROS 2, creates the controller node, and keeps it running to process sensor data and publish driving commands.

### 8.5 Program Execution Flow

```text
Initialize ROS 2
       |
Receive LiDAR and Odometry
       |
Process LiDAR Data
       |
Detect and Extend Obstacles
       |
Find the Largest Free Space
       |
Calculate Steering and Speed
       |
Publish Drive Commands
       |
Update Lap Statistics
       |
Repeat
```

**Note:** The controller performs obstacle avoidance and lap-time tracking. It does not directly detect collisions or verify collision-free laps. The completion of 10 consecutive laps without collision must be verified separately in the simulator.

## 9. Installation and Setup

### 9.1 Load ROS 2 Environment

```bash
source /opt/ros/humble/setup.bash
```

### 9.2 Navigate to the F1TENTH Workspace

```bash
cd ~/F1Tenth-Repository
```

Build the workspace if necessary:

```bash
colcon build
```

Load the workspace:

```bash
source install/setup.bash
```

## 10. Execution Instructions

The simulator and controller should be started in separate terminals.

### Terminal 1 – Start the Simulator

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash

ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

### Terminal 2 – Start the Controller

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash

cd ~/Downloads
python3 disparity_controller.py --ros-args \
-p evolve:=true \
-p max_range:=20.0 \
-p vmax:=20.0 \
-p vmax_max:=30
| Parameter | Value | Description |
|---|---:|---|
| `python3` | — | Runs the program using Python 3. |
| `disparity_controller.py` | — | Python file containing the vehicle controller. |
| `--ros-args` | — | Indicates that the following arguments are ROS 2 parameters. |
| `evolve` | `true` | Enables the automatic evolution or speed-tuning mode, depending on the controller implementation. |
| `max_range` | `20.0` | Sets the maximum LiDAR processing range to 20 meters. |
| `vmax` | `20.0` | Sets the target maximum speed to 20 m/s, if the controller uses m/s. |
| `vmax_max` | `30` | Sets the upper speed limit for automatic speed adjustment. |
The controller filename should match the actual Python file.

### Verify ROS 2 Topics

Check available topics:

```bash
ros2 topic list
```

Monitor LiDAR data:

```bash
ros2 topic echo /scan
```

Monitor driving commands:

```bash
ros2 topic echo /drive
```

### Live Parameter Tuning

The controller supports runtime parameter adjustment.

For example:

```bash
ros2 param set /disparity_controller max_speed 5.0
```

This changes the maximum configured speed while the node is running.

---

## 10. Results and Evidence
Test

| Evaluation Metric | Result | Status |
|---|:---:|:---:|
| **Test 1: 10 Consecutive Laps Without Collisions** | **10/10** | ✅ Completed & Verified |
| **Average Lap Time** | 46.956| ✅Verified |
| **Average Speed** | 13.253 m/s | ✅Verified |
| **Overall Status** | — | ✅ Completed |
### 11.4 Demonstration Video + Picture +Ros2 bag
(https://youtu.be/609-2M3k5UM?si=D0ZY09tSSZWHkWQK)
 <img width="790" height="317" alt="Screenshot from 2026-12-07 21-13-16" src="https://github.com/user-attachments/assets/7e289b7e-8a1e-4eec-ba48-8464d5352bb8" />
https://drive.google.com/drive/folders/1JEm67DDCbB30ARd6f3K6I47EdBP-lH5m?usp=drive_link
---

## 11. Conclusion

The Static Obstacle Challenge focuses on developing an autonomous racing controller capable of navigating a track containing five static obstacles.

The F1TENTH V4 controller combines LiDAR-based perception, the Disparity Extender algorithm, free-space detection, steering control, and adaptive speed planning.

The LapTimer class provides lap tracking and performance statistics, allowing the driving performance to be evaluated during simulation.

The final objective is to demonstrate reliable autonomous driving by completing 10 consecutive laps without colliding with any static obstacle.

The final performance must be supported by simulation results, lap records, and video evidence.
