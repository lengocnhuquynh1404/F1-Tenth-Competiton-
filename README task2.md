# Multi-Car Dynamic Overtaking – Challenge 2 (ROS 2)

> One **EGO** car must overtake **three OPP** cars and complete **10 consecutive laps with zero collisions**.
> Items in `<angle brackets>` are placeholders: replace them with your own values.

![demo](docs/demo.gif)

## Table of Contents
1. [Project Overview](#1-project-overview)
2. [Challenge 2 Requirements](#2-challenge-2-requirements)
3. [System Architecture](#3-system-architecture)
4. [Multi-Car Communication](#4-multi-car-communication)
5. [Dynamic Overtaking Algorithm](#5-dynamic-overtaking-algorithm)
6. [Collision Avoidance](#6-collision-avoidance)
7. [Installation and Configuration](#7-installation-and-configuration)
8. [How to Run](#8-how-to-run)
9. [ROS 2 Bag Recording and CSV Conversion](#9-ros-2-bag-recording-and-csv-conversion)
10. [Testing and Results](#10-testing-and-results)

---

## 1. Project Overview

This project implements an autonomous multi-car racing scenario in ROS 2 (`<Humble/Jazzy>`) on `<simulator / real track>`.
Four vehicles share one track: the **EGO** car runs our overtaking planner, while three **OPP** (opponent) cars drive
at fixed or slightly varying speeds. The EGO car must pass all opponents safely and keep racing until 10 laps are done.

Main contributions:
- A multi-car setup with isolated namespaces (`/ego`, `/opp1`, `/opp2`, `/opp3`).
- A dynamic overtaking planner based on a state machine and a lateral-offset path.
- A layered collision-avoidance module (time-to-collision + emergency brake).
- Automatic rosbag recording and CSV export for analysis.

## 2. Challenge 2 Requirements

| # | Requirement | How it is verified |
|---|---|---|
| R1 | 1 EGO car and 3 OPP cars on the same track | Launch file spawns 4 cars (`ego`, `opp1`, `opp2`, `opp3`) |
| R2 | Initial gap between consecutive cars is **5 m** | Start poses logged in `/<car>/odom`; checked by `scripts/check_start_gap.py` |
| R3 | EGO must overtake **all 3** OPP cars | Overtake events recorded in `/ego/overtake_status` and in the CSV |
| R4 | Complete **10 consecutive laps** | Lap counter node publishes `/ego/lap_count` |
| R5 | **No collision** during the whole run | Collision flag stays `false`; minimum distance in CSV is above `<safety_margin>` m |

Initial layout (front to back, 5 m between neighbouring cars):

```
 start line ──►
 [OPP3] ──5 m── [OPP2] ──5 m── [OPP1] ──5 m── [EGO]
```

## 3. System Architecture

```
                 ┌────────────────────────── per car (namespace) ──────────────────────────┐
 Sensors         │  /scan, /odom                                                           │
 (LiDAR, odom) ─►│  ┌────────────┐   ┌──────────────┐   ┌───────────────┐   ┌───────────┐ │
                 │  │ Perception │──►│  Overtaking  │──►│   Collision   │──►│  Control  │─┼─► /drive
 Other cars' ───►│  │ (opp track)│   │  Planner     │   │   Avoidance   │   │ (pure     │ │
 /odom           │  └────────────┘   │ (state mach.)│   │ (TTC, brake)  │   │ pursuit)  │ │
                 │                   └──────────────┘   └───────────────┘   └───────────┘ │
                 └──────────────────────────────────────────────────────────────────────────┘
                              Lap counter  ·  Rosbag recorder  ·  Logger
```

| Package / node | Role |
|---|---|
| `my_pkg/opp_driver` | Drives each OPP car at a constant speed along the centerline |
| `my_pkg/perception` | Estimates positions and speeds of the other cars from `/odom` (and `/scan`) |
| `my_pkg/overtake_planner` | State machine and lateral-offset path generation |
| `my_pkg/collision_guard` | Computes TTC and overrides the drive command if needed |
| `my_pkg/controller` | Path tracking (`<pure pursuit / Stanley>`) |
| `my_pkg/lap_counter` | Counts laps by crossing the start line |
## 3.1. Project Structure

The repository is organized to separate controller implementations, launch scripts, recorded data, and evaluation results.

```text
F1TENTH-Challenge-2/
│
├── README.md
│
├── controllers/
│   ├── ego_controller.py
│   └── opp_controller.py
│
├── launch/
│   └── run_all_cars.sh
│
├── scripts/
│   ├── bag_to_csv.py
│   └── check_start_gap.py
│
├── config/
│   ├── params.yaml
│   └── start_poses.yaml
│
├── data/
│   └── bags/
│
├── results/
│   ├── plots/
│   └── logs/
│
└── docs/
    ├── system_architecture.md
    └── demo/
```


## 4. Multi-Car Communication

All cars run in the same ROS 2 graph (same `ROS_DOMAIN_ID=<id>`) and are separated by namespaces.

| Topic | Type | Direction | Purpose |
|---|---|---|---|
| `/<car>/odom` | `nav_msgs/Odometry` | pub | Pose and velocity of each car |
| `/<car>/scan` | `sensor_msgs/LaserScan` | pub | LiDAR scan (EGO uses it for obstacles) |
| `/<car>/drive` | `ackermann_msgs/AckermannDriveStamped` | sub | Speed and steering command |
| `/ego/overtake_status` | `std_msgs/String` | pub | Current state and target OPP |
| `/ego/lap_count` | `std_msgs/Int32` | pub | Completed laps |
| `/ego/min_distance` | `std_msgs/Float32` | pub | Smallest distance to any OPP |
| `/ego/collision` | `std_msgs/Bool` | pub | `true` if a collision is detected |

EGO subscribes to `/opp1/odom`, `/opp2/odom`, `/opp3/odom` to know where every opponent is, and uses
`/ego/scan` as a second source for safety.

## 5. Dynamic Overtaking Algorithm

The planner is a finite state machine:

```
 FOLLOW ──(gap < d_follow and side free)──► PREPARE ──► OVERTAKE ──(passed by d_clear)──► MERGE ──► FOLLOW / FREE_RUN
    ▲                                           │                                          │
    └────────────(side blocked → abort)─────────┘                                          └─ next OPP or free run
```

| State | Behaviour |
|---|---|
| `FREE_RUN` | No OPP ahead within `<d_detect>` m. Follow the centerline at `v_max`. |
| `FOLLOW` | Keep a safe gap behind the target OPP, match its speed. |
| `PREPARE` | Check that the adjacent lane is free for `<t_check>` s and that there is enough straight length. |
| `OVERTAKE` | Shift laterally by `<offset>` m (smooth curve), accelerate, pass the target. |
| `MERGE` | After the EGO is `<d_clear>` m ahead, return to the centerline smoothly. |

Key points:
- **Lateral offset path:** the reference path is the centerline shifted by `offset(s)`, a smooth (cosine/quintic) function of
  the distance along the track, so steering stays continuous.
- **Side selection:** choose the side with more free space from the LiDAR scan.
- **Multiple opponents:** overtake the nearest one first, then re-target the next one. The overtake is recorded when
  the EGO's longitudinal position (`s`) is larger than the OPP's by `d_clear`.
- **Abort rule:** if the side becomes blocked or TTC drops below the threshold, return to `FOLLOW`.

Parameters (`config/params.yaml`):

| Parameter | Default | Meaning |
|---|---|---|
| `v_max` | `<3.0>` m/s | EGO maximum speed |
| `d_detect` | `<8.0>` m | Detection distance |
| `d_follow` | `<2.5>` m | Distance to start considering an overtake |
| `offset` | `<0.6>` m | Lateral shift during overtaking |
| `d_clear` | `<1.5>` m | Gap needed before merging back |
## 5.1. EGO Priority and Overtaking Strategy

The EGO vehicle is the primary vehicle responsible for completing the overtaking challenge.

The control strategy should prioritize the EGO vehicle when it encounters an obstacle at the same time as an opponent vehicle.

The intended priority policy is:

1. EGO maintains its autonomous navigation and overtaking objective.
2. Opponent vehicles should avoid interfering with the EGO vehicle's overtaking trajectory.
3. EGO evaluates the available driving space before selecting an overtaking direction.
4. If the selected side becomes unsafe, EGO reduces speed or postpones the overtaking maneuver.
5. After passing an opponent, EGO returns smoothly to its normal racing trajectory.

This priority policy is intended to reduce unnecessary conflicts between vehicles while maintaining safe navigation.

## 5.2. Multi-Vehicle Control

The simulator contains four vehicles:

| Vehicle | Role | Responsibility |
|---|---|---|
| EGO | Main vehicle | Autonomous overtaking and lap completion |
| OPP | Opponent | Maintains its racing trajectory |
| OPP2 | Opponent | Maintains its racing trajectory |
| OPP3 | Opponent | Maintains its racing trajectory |

Each vehicle must receive the correct control commands.

The controller configuration must ensure that:

- The EGO controller publishes commands only to the EGO vehicle.
- Each OPP controller publishes commands only to its assigned vehicle.
- Sensor data is associated with the correct vehicle.
- No two controllers unintentionally publish commands to the same drive topic.

## 5.3. Safety and Recovery Behaviour

Safe navigation is essential throughout the 10-lap challenge.

The EGO controller should consider:

- Front obstacle distance.
- Available free space on both sides.
- Relative position of opponent vehicles.
- Safe overtaking and merging conditions.
- Speed reduction when the available driving space becomes insufficient.

If an overtaking maneuver cannot be completed safely, the controller should prioritize maintaining a safe driving condition rather than forcing the maneuver.

## 6 Key Code Improvements (V3.2 → V4)
### 6.1 Configurable ROS 2 Topics – Multi-Car Support

```python
DEFAULTS = {
    'scan_topic': '/scan',
    'drive_topic': '/drive',
    'label': 'ego',
    'odom_topic': '/ego_racecar/odom',
}
```

**Explanation:**

Replaced fixed topic configuration with ROS 2 parameters. Each vehicle can now use its own LiDAR, Odometry and Drive topics.

This allows the same controller file to run independently for EGO, OPP, OPP2 and OPP3.

### 6.2 Vehicle Identification and Monitoring

```python
self.label = str(self.get_parameter('label').value)

def log(self, msg):
    print(f"[{self.label}] {msg}", flush=True)
```

**Explanation:**

Introduced vehicle labels to distinguish terminal messages from different controller instances. This makes multi-vehicle monitoring easier.

### 6.3 Improved Gap Target Selection

**dynamic_controller:**

```python
cand_idx = np.arange(lo, hi + 1)

best_rel = cand_idx[
    np.argmin(np.abs(angles[i0 + cand_idx]))
]

target_angle = angles[i0 + best_rel]
```

**dynamic_controllerV2:**

```python
target_angle = angles[i0 + (lo + hi) // 2]
```

**Explanation:**

dynamic_controller selected the direction closest to the forward-facing angle (0 radians) within the chosen gap.

dynamic_controllerV2 selects the geometric midpoint of the gap instead. This changes the target direction selection strategy and may produce different steering behaviour.

### 6.4 Added Steering-Based Speed Control

```python
v_steer = self.max_speed * (
    1.0 - self.steer_speed_drop *
    min(1.0, abs(steering) / self.max_steering)
)
```

**Explanation:**

Introduced an additional speed limit based on steering angle.

When the steering angle increases, the allowed speed decreases. This helps reduce speed during sharper turns.

### 6.5 Updated Final Speed Calculation

**dynamic_controller:**

```python
speed = min(
    self.max_speed,
    v_lat,
    v_brake,
    v_front
)
```

**dynamic_controllerV2:**

```python
speed = min(
    self.max_speed,
    v_lat,
    v_brake,
    v_front,
    v_steer
)
```

**Explanation:**

dynamic_controllerV2 adds `v_steer` to the existing speed constraints. The controller selects the lowest permitted speed among maximum speed, curvature, obstacle distance, front-obstacle braking and steering angle.

### 6.6 Added Lap Timing Completion State

```python
self.timing_over = True
```

**Explanation:**

Introduced a separate state to indicate that lap timing has finished.

Unlike dynamic_controller, which stops the vehicle after reaching the target lap count by default, V4 can finish timing while allowing the vehicle to continue driving. Automatic stopping remains configurable through `stop_after_laps`.

---

### Summary

The main improvements in dynamic_controllerV2 are:
1. Configurable ROS 2 topics for multiple vehicle instances.
2. Individual vehicle identification and terminal monitoring.
3. Modified gap target selection.
4. Additional steering-based speed control.
5. More comprehensive speed planning.
6. Separate lap-timing completion and vehicle-stopping logic.
   
## 7. Installation and Configuration

Requirements: Ubuntu `<22.04/24.04>`, ROS 2 `<Humble/Jazzy>`, Python 3, `colcon`, Git LFS.

```bash
sudo apt install ros-$ROS_DISTRO-ackermann-msgs ros-$ROS_DISTRO-rosbag2-storage-mcap git-lfs
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/<user>/ros2-project.git
cd ~/ros2_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=<id>
```

Configuration files:
- `src/my_pkg/config/params.yaml`: planner, controller and safety parameters.
- `src/my_pkg/config/start_poses.yaml`: start pose of each car (5 m spacing).

## 8. How to Run

```bash
# 1) Start simulator / track, spawn 1 EGO + 3 OPP with 5 m spacing
Step 1: Initialize ROS 2 environment
source /opt/ros/humble/setup.bash

Step 2: Initialize F1TENTH workspace
source ~/F1Tenth-Repository/install/setup.bash

Step 3: Launch F1TENTH Simulator Bridge
ros2 launch ~/Downloads/gym_bridge_launch.py
# 2) Run ego & opp,opp2,opp3
source /opt/ros/humble/setup.bash
cd ~/Downloads
trap 'kill $(jobs -p) 2>/dev/null' INT TERM

# opp (xe 1)
python3 disparity_multiV2.py --ros-args -r __node:=opp -p role:=opp -p max_speed:=8.0\
  -p scan_topic:=/opp_racecar/scan -p odom_topic:=/opp_racecar/odom -p drive_topic:=/opp_racecar/drive &

# opp2 (xe 2)
python3 disparity_multiV2.py --ros-args -r __node:=opp2 -p role:=opp -p max_speed:=8.0 \
  -p scan_topic:=/opp2/scan -p odom_topic:=/opp2/odom -p drive_topic:=/opp2/drive &

# opp3 (xe 3)
python3 disparity_multiV2.py --ros-args -r __node:=opp3 -p role:=opp -p max_speed:=8.0 \
  -p scan_topic:=/opp3/scan -p odom_topic:=/opp3/odom -p drive_topic:=/opp3/drive &
    1. 
# ego
python3 disparity_multiV2.py --ros-args -r __node:=ego -p role:=ego -p max_speed:=15.0 \
  -p scan_topic:=/scan -p odom_topic:=/ego_racecar/odom -p drive_topic:=/drive \
  -p other_odoms:=/opp_racecar/odom,/opp2/odom,/opp3/odom &

The run ends automatically when `/ego/lap_count` reaches `10`.
## Multi-Vehicle Controller Launch Script

### 8.1 Overview

A Shell Script is used to launch four independent ROS 2 vehicle controllers simultaneously:

- EGO: Main vehicle.
- OPP: Opponent vehicle 1.
- OPP2: Opponent vehicle 2.
- OPP3: Opponent vehicle 3.

All vehicles use the same Python controller (`disparity_multiV2.py`) but operate with separate ROS 2 Nodes and Topics.

### 2. Environment Setup

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
cd ~/Downloads
```

**Explanation:**

- `source /opt/ros/humble/setup.bash`: Initializes the ROS 2 Humble environment.
- `source ~/F1Tenth-Repository/install/setup.bash`: Loads the built F1TENTH workspace packages.
- `cd ~/Downloads`: Changes the working directory to the location of the controller script.

### 3. Process Management

```bash
trap 'kill $(jobs -p) 2>/dev/null' INT TERM
```

**Explanation:**

Registers a termination handler to stop background controller processes when the script receives an interrupt or termination signal.

### 4. Launch OPP1

```bash
python3 disparity_multiV2.py --ros-args \
-r __node:=opp \
-p role:=opp \
-p max_speed:=8.0 \
-p scan_topic:=/opp_racecar/scan \
-p odom_topic:=/opp_racecar/odom \
-p drive_topic:=/opp_racecar/drive &
```

**Explanation:**

Starts the first opponent controller with its own ROS 2 Node, LiDAR input, Odometry input and Drive output.

### 5. Launch OPP2

```bash
python3 disparity_multiV2.py --ros-args \
-r __node:=opp2 \
-p role:=opp \
-p max_speed:=8.0 \
-p scan_topic:=/opp2/scan \
-p odom_topic:=/opp2/odom \
-p drive_topic:=/opp2/drive &
```

**Explanation:**

Starts the second opponent controller using independent ROS 2 Topics.

### 6. Launch OPP3

```bash
python3 disparity_multiV2.py --ros-args \
-r __node:=opp3 \
-p role:=opp \
-p max_speed:=8.0 \
-p scan_topic:=/opp3/scan \
-p odom_topic:=/opp3/odom \
-p drive_topic:=/opp3/drive &
```

**Explanation:**

Starts the third opponent controller, allowing it to operate independently from the other vehicles.

### 7. Launch EGO

```bash
python3 disparity_multiV2.py --ros-args \
-r __node:=ego \
-p role:=ego \
-p max_speed:=15.0 \
-p scan_topic:=/scan \
-p odom_topic:=/ego_racecar/odom \
-p drive_topic:=/drive \
-p other_odoms:=/opp_racecar/odom,/opp2/odom,/opp3/odom &
```

**Explanation:**

Starts the main EGO controller.

The `other_odoms` parameter provides the controller with the Odometry topic names of the three opponent vehicles. The controller must implement the corresponding subscriptions and processing logic to use this information.

### 8.8 Multi-Vehicle Topic Configuration

| Vehicle | ROS Node | LiDAR Topic | Odometry Topic | Drive Topic |
|---|---|---|---|---|
| EGO | `ego` | `/scan` | `/ego_racecar/odom` | `/drive` |
| OPP | `opp` | `/opp_racecar/scan` | `/opp_racecar/odom` | `/opp_racecar/drive` |
| OPP2 | `opp2` | `/opp2/scan` | `/opp2/odom` | `/opp2/drive` |
| OPP3 | `opp3` | `/opp3/scan` | `/opp3/odom` | `/opp3/drive` |

### 10. System Architecture

The system uses one shared Python controller implementation to operate four independent vehicle instances.

Each instance receives its own LiDAR and Odometry data and publishes its own Ackermann drive commands.

**Important:** This launch script starts the four controller processes. The F1TENTH Gym Simulator and its ROS 2 Bridge must already be running, and the simulator must be configured to spawn all four vehicles.

The `other_odoms` parameter alone does not implement opponent tracking or coordinated overtaking. These functions require additional logic in the controller.
## 8.1. Execution Workflow

The recommended execution workflow is:

1. Build and source the ROS 2 workspace.
2. Launch the F1TENTH simulator.
3. Verify that all four vehicles are spawned correctly.
4. Check the ROS 2 topics for each vehicle.
5. Start the opponent controllers.
6. Start the EGO controller.
7. Monitor vehicle movement and overtaking behaviour.
8. Record the simulation using ROS 2 Bag.
9. Convert recorded data into CSV files.
10. Evaluate the final racing performance.


## 9. ROS 2 Bag Recording and CSV Conversion

Record all important topics (MCAP format):

```bash
ros2 bag record -o data/bags/challenge2_run01 --storage mcap \
  /ego/odom /opp1/odom /opp2/odom /opp3/odom \
  /ego/drive /ego/scan /ego/overtake_status /ego/lap_count /ego/min_distance /ego/collision /tf
```

Inspect and replay:

```bash
ros2 bag info data/bags/challenge2_run01
ros2 bag play data/bags/challenge2_run01 --clock
```

Convert odometry topics to CSV (`scripts/bag_to_csv.py`):

```python
import csv, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag, topic_list = sys.argv[1], sys.argv[2:]          # e.g. /ego/odom /opp1/odom
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
files = {t: open(t.strip('/').replace('/', '_') + '.csv', 'w', newline='') for t in topic_list}
writers = {t: csv.writer(f) for t, f in files.items()}
for w in writers.values():
    w.writerow(['time_s', 'x', 'y', 'vx'])
while reader.has_next():
    topic, data, t_ns = reader.read_next()
    if topic in writers:
        m = deserialize_message(data, get_message(types[topic]))
        p, v = m.pose.pose.position, m.twist.twist.linear
        writers[topic].writerow([t_ns * 1e-9, p.x, p.y, v.x])
for f in files.values():
    f.close()
```

Usage: `python3 scripts/bag_to_csv.py data/bags/challenge2_run01 /ego/odom /opp1/odom /opp2/odom /opp3/odom`

The CSV files are then used to plot trajectories, speeds, and the EGO–OPP distance over time.

## 10. Testing and Results
| Evaluation Metric | Result | Status |
|---|:---:|:---:|
| **Test 1: 10 Consecutive Laps Without Collisions** | **10/10** | ✅ Completed & Verified |
| **Test 2: One **EGO** car must overtake **three OPP** cars and complete **10 consecutive laps with zero collisions** |  | ✅ Completed |
| **Average Lap Time Of Ego** | 62.54| ✅Verified |
| **Overall Status** | — | ✅ Completed |

## 10.1. Experimental Evidence

The following evidence should be included in the repository:

Ego picture
<img width="610" height="290" alt="Screenshot from 2026-12-07 03-37-30" src="https://github.com/user-attachments/assets/93afea35-b1e5-4b66-adda-5ba126d6997f" />

Opp3
<img width="606" height="289" alt="Screenshot from 2026-12-07 03-38-07" src="https://github.com/user-attachments/assets/7273c178-459c-4084-a54d-e01f34035bd1" />

Opp2
<img width="605" height="282" alt="Screenshot from 2026-12-07 03-38-31" src="https://github.com/user-attachments/assets/4fb54137-bcdd-45bb-b0e8-4656575988e4" />

Opp
<img width="607" height="285" alt="Screenshot from 2026-12-07 03-38-18" src="https://github.com/user-attachments/assets/7a1eaf04-09c3-42ce-bf9e-2f905ffbbe61" />

Video: (https://youtu.be/2C4cpDuolls?si=H8d5fuBw8XK_HJVu)
- CSV files link : https://drive.google.com/drive/folders/1epVBUELibzTPSohq_N1vT33Jg6VcJ6Cp?usp=drive_link


