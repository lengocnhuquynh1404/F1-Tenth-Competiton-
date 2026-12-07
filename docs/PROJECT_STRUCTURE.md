# Project Structure

This repository is organized as a ROS 2 project scaffold aligned with the F1TENTH assignment.

```text
F1-Tenth-Competiton-/
├── README.md
├── controllers/
│   └── integrated_controller.py       # Integrated prototype (needs simulator validation)
├── src/
│   ├── controllers/                   # ROS 2 Python package scaffold
│   │   ├── controllers/
│   │   │   ├── ego_overtake_node.py
│   │   │   ├── opponent_controller.py
│   │   │   ├── gap_node.py
│   │   │   └── race_monitor.py
│   │   └── launch/four_cars.launch.py
│   └── f1tenth_gym_ros/
│       ├── config/sim.yaml
│       └── maps/
├── config/                            # assignment-level parameters
├── launch/                             # top-level launch helpers
├── scripts/                            # bag and validation scripts
├── docs/
│   ├── ROSBAG_GUIDE.md
│   └── images/                         # screenshots / figures
├── videos/                             # demonstration videos or links
├── data/bags/                          # ROS 2 bag output (not committed)
├── results/
│   ├── logs/
│   └── plots/
└── tests/                               # validation criteria and test notes
```

## Notes

- The files inside `src/controllers/controllers/` are scaffolds and currently raise
  `NotImplementedError`; they are not launch-ready.
- The integrated controller is preserved separately at `controllers/integrated_controller.py`.
- Configure simulator-specific topics, bridge parameters, and car poses before running.
- Save evidence for the 10-lap and collision-free requirements after actual simulation runs.
