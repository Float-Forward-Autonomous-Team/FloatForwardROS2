"""Launch a race stage plus everything the Foxglove dashboard needs, next to a running `make vrx`.

Starts foxglove_bridge, the circle driver (placeholder race stage), the GPS track
and the ground-truth obstacle markers. With public:=true (the default) it also starts
a second, read-only foxglove_bridge on port 8766 for the public live page, plus the
node that turns the cameras into small JPEGs for it. Start the simulator first: the driver frees
the boat from its start platform only during its first seconds.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build the launch description for the race stage and dashboard nodes."""
    thrust = LaunchConfiguration("thrust")
    steer = LaunchConfiguration("steer")

    return LaunchDescription(
        [
            DeclareLaunchArgument("thrust", default_value="600.0", description="engine thrust, N"),
            DeclareLaunchArgument("steer", default_value="0.3", description="engine angle, rad"),
            DeclareLaunchArgument(
                "foxglove", default_value="true", description="also start foxglove_bridge"
            ),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                condition=IfCondition(LaunchConfiguration("foxglove")),
                output="screen",
            ),
            DeclareLaunchArgument(
                "public",
                default_value="true",
                description="also start the read-only bridge for the public live page",
            ),
            IncludeLaunchDescription(
                os.path.join(get_package_share_directory("boat"), "launch", "public.launch.py"),
                condition=IfCondition(LaunchConfiguration("public")),
            ),
            Node(
                package="boat",
                executable="circle_driver",
                name="circle_driver",
                parameters=[{"thrust": thrust, "steer": steer}],
                output="screen",
            ),
            Node(package="boat", executable="gps_track", name="gps_track", output="screen"),
            Node(
                package="boat", executable="obstacle_truth", name="obstacle_truth", output="screen"
            ),
        ]
    )
