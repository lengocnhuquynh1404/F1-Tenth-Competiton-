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
| OPP1 | Opponent | Maintains its racing trajectory |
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

## 6. Collision Avoidance

Three layers run in parallel; the safest command always wins.

1. **Planning layer:** the lateral offset keeps at least `<safety_margin>` m from each OPP (car size + margin).
2. **TTC layer:** `TTC = distance / closing_speed`. If `TTC < <ttc_warn>` s the EGO slows down proportionally.
3. **Emergency layer:** if `TTC < <ttc_stop>` s, or the LiDAR sees an object closer than `<d_stop>` m in the driving cone, the
   speed is set to 0 and the planner returns to `FOLLOW`.

A collision is flagged when `min_distance < <collision_dist>` m, and it is published on `/ego/collision`.
A valid run requires this flag to stay `false` for all 10 laps.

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
ros2 launch my_pkg multi_car.launch.py use_sim_time:=true

# 2) Start OPP drivers
ros2 launch my_pkg opp.launch.py speed:=<2.0>

# 3) Start EGO stack (perception, planner, collision guard, controller)
ros2 launch my_pkg ego.launch.py

# 4) Monitor
ros2 topic echo /ego/lap_count
ros2 topic echo /ego/overtake_status
ros2 topic echo /ego/collision
```

The run ends automatically when `/ego/lap_count` reaches `10`.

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

| Run | Laps completed | OPP overtaken | Collisions | Min distance (m) | Avg lap time (s) | Result |
|---|---|---|---|---|---|---|
| 1 | `<10/10>` | `<3/3>` | `<0>` | `<0.xx>` | `<xx.x>` | `<Pass>` |
| 2 | | | | | | |
| 3 | | | | | | |

Pass criteria: initial gaps equal 5 m, all 3 OPP overtaken, 10 consecutive laps, no collision.

Add to `docs/`:
- Trajectory plot of EGO and the three OPP cars.
- Plot of `min_distance` over time (must stay above the collision threshold).
- Short demo video / GIF of an overtaking sequence.
- Links to the full rosbags (see `data/README.md`).
## 10.1. Performance Metrics

The following metrics should be used to evaluate the system:

| Metric | Description | Target |
|---|---|---|
| Lap completion | Number of completed EGO laps | 10 |
| Overtaking count | Number of opponents passed | 3 |
| Collision count | Number of collisions | 0 |
| Initial spacing | Distance between consecutive cars | 5 m |
| Average lap time | Average time required per lap | Record actual value |
| Minimum separation | Minimum measured distance between vehicles | Record actual value |
| Controller stability | Ability to maintain stable navigation | No uncontrolled behaviour |

## 10.2. Known Limitations

The system may be affected by:

- LiDAR measurement noise.
- Delayed sensor information.
- Limited free space during overtaking.
- Sudden changes in opponent trajectories.
- ROS 2 topic configuration errors.
- Controller conflicts between vehicles.

These limitations should be considered when tuning the controller and evaluating the final results.

## 10.3. Future Improvements

Potential improvements include:

- More accurate relative-position and velocity estimation.
- Adaptive overtaking-side selection.
- Improved speed control during overtaking.
- Better coordination between EGO and OPP vehicles.
- More robust obstacle detection.
- Automated performance analysis from ROS 2 Bag data.

## 10.4. Experimental Evidence

The following evidence should be included in the repository:

- Screenshot of the simulator showing all four vehicles.
- Screenshot or video showing EGO overtaking all three OPP vehicles.
- Lap completion log showing 10 consecutive laps.
- CSV files containing vehicle odometry.
- Trajectory plots for all four vehicles.
- Evidence confirming zero collisions.

