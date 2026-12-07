# ROS 2 Bag Recording Guide

This is the required data-recording procedure for the F1Tenth experiment.

## 1. Create a folder and record

From the ROS 2 workspace (or repository root):

```bash
mkdir -p data/bags
cd data/bags
ros2 bag record -a -o f1tenth_run_01
```

- `ros2 bag record`: starts a recording.
- `-a`: records all available topics.
- `-o f1tenth_run_01`: output bag directory name.

During recording, ROS 2 prints the topics and message counts being recorded. Make sure the simulator and all robots are running before starting the record command.

## 2. Stop the recording

Press:

```text
Ctrl + C
```

The bag will be saved in `data/bags/f1tenth_run_01/` (assuming you started recording from `data/bags`).

## 3. Verify the bag

```bash
ros2 bag info f1tenth_run_01
```

Review duration, message count, topics, message types, and storage format. Check that scan, odometry, drive command, and TF topics are present where available.

## 4. Replay

Normal playback:

```bash
ros2 bag play f1tenth_run_01
```

Half-speed playback:

```bash
ros2 bag play f1tenth_run_01 --rate 0.5
```

## Notes

- Run the commands in a sourced ROS 2 environment.
- Recording all topics can create large files. Ensure adequate disk space.
- Keep the bag folder as experiment data; do not commit large bag files to Git unless the instructor explicitly requires it.
