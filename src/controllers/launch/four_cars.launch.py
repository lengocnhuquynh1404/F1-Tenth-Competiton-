"""Launch-file scaffold for EGO + three opponents.

TODO: after adding the console scripts to setup.py, create Node actions for:
- EGO (controller with overtaking enabled)
- OPP
- OPP2
- OPP3

Pass each vehicle's topic names, initial pose, speed, and shared lap target
through ROS parameters. Check simulator namespace/topic conventions first.
"""
from launch import LaunchDescription


def generate_launch_description():
    # This minimal launch description intentionally does not start nodes yet.
    # Add Node actions once the controller entry points are implemented.
    return LaunchDescription([])
