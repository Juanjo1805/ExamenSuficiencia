"""Compatibility wrapper.

The exam simulator uses the Ackermann car from ackermann.launch.py.
This file is kept so old commands using gz_spawn.launch.py still run
the correct car.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    gazebo_pkg = get_package_share_directory("juanjo_gazebo")
    ackermann_launch = os.path.join(
        get_package_share_directory("juanjo_bringup"),
        "launch",
        "ackermann.launch.py",
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("gz_mode", default_value="true"),
        DeclareLaunchArgument(
            "world",
            default_value=os.path.join(gazebo_pkg, "worlds", "RaceTrack.sdf"),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ackermann_launch),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "gz_mode": LaunchConfiguration("gz_mode"),
                "world": LaunchConfiguration("world"),
            }.items(),
        ),
    ])
