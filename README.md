# F1Tenth Competition Project

ROS 2 controller project for the F1Tenth simulator. The project is organized around the assignment's two challenges and the required ROS 2 bag recording workflow.

## Assignment requirements

### Challenge 1 — Static Obstacle Challenge
- Add **5 static obstacles** to the assigned track.
- The robot must complete **10 consecutive laps**.
- **No collision** with any obstacle is allowed.
- Controller: the algorithm developed in the first part (LiDAR-based obstacle avoidance / Disparity Extender).

### Challenge 2 — Dynamic Obstacle Challenge (Robot Overtaking)
- Run **4 robots total**: the original EGO robot and **3 additional OPP robots**.
- Place the robots consecutively, with **5 meters between each neighboring robot**.
- The original EGO robot must start **behind all three OPP robots**.
- EGO must overtake the robots, treating them as dynamic obstacles.
- EGO and OPP robots must use algorithms developed during the first part of the project.
- All robots must complete **10 consecutive laps without collisions** on the assigned track.

Formation at the start (front to rear):

```text
Direction of travel ──►
[OPP3] ── 5 m ── [OPP2] ── 5 m ── [OPP1] ── 5 m ── [EGO]
```

> The 5 m requirement is the distance between consecutive cars; verify actual initial poses using odometry in the simulator.

## Project layout

```text
F1-Tenth-Competiton-/
├── README.md
├── README task2.md             # Existing Task-2 notes/design
├── controllers/
│   ├── integrated_controller.py
│   ├── ego_controller.py
│   └── opp_controller.py
├── launch/
│   └── run_all_cars.sh
├── config/
│   ├── params.yaml
│   └── start_poses.yaml
├── scripts/
│   ├── record_bag.sh
│   └── check_start_gap.py
├── data/
│   └── bags/
├── results/
│   ├── logs/
│   └── plots/
└── docs/
    └── ROSBAG_GUIDE.md
```

Some paths above are planned scaffold locations; add the controller, launch, and configuration files used by your simulator/package there.

## Run and evaluate

1. Start the F1Tenth simulator and load the assigned track.
2. For Challenge 1, configure the track with five static obstacles and run the controller for ten consecutive laps.
3. For Challenge 2, spawn three OPP robots and the EGO robot in the required 5 m formation, with EGO at the rear.
4. Verify lap count and collision-free behavior for all cars.
5. Record the experiment with ROS 2 bag (instructions below).
6. Keep logs, plots, and bag recordings under `results/` and `data/bags/` respectively.

## ROS 2 bag recording

Record all active topics:

```bash
mkdir -p data/bags
cd data/bags
ros2 bag record -a -o f1tenth_run_01
```

Stop recording with **Ctrl+C**. Inspect, replay, and slow playback:

```bash
ros2 bag info f1tenth_run_01
ros2 bag play f1tenth_run_01
ros2 bag play f1tenth_run_01 --rate 0.5
```

More details: [docs/ROSBAG_GUIDE.md](docs/ROSBAG_GUIDE.md).

## Requirements / environment

- ROS 2 installation compatible with the F1Tenth simulator and your workspace.
- F1Tenth simulator, assigned map/track, and required ROS 2 message packages.
- Ensure all robot topics/namespaces match your launch and controller configuration.

## Submission checklist

- [ ] Challenge 1: five static obstacles configured.
- [ ] Challenge 1: ten consecutive laps with zero collisions.
- [ ] Challenge 2: four robots launched; EGO starts behind the three OPP robots.
- [ ] Challenge 2: 5 m spacing between consecutive initial robot poses verified.
- [ ] Challenge 2: EGO overtakes the three dynamic obstacles.
- [ ] All robots complete ten consecutive laps without collisions.
- [ ] ROS 2 bag recorded, saved, and verified with `ros2 bag info`.
- [ ] Include experiment logs / results.
