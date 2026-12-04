"""Launch the public side of the live page: a read-only bridge, small camera JPEGs and lidar.

Included by race.launch.py and race_day.launch.py. The bridge on port 8766 is the one exposed to
the internet through the tunnel. It can only stream the topics below; clients cannot publish,
call services or read and set parameters, so nothing reaching it can command the boat.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# The only topics the public page may see. Full-match regexes, as foxglove_bridge expects.
# Keep in step with scripts/check_public_bridge.mjs and PUBLIC_TOPICS in the Makefile.
PUBLIC_TOPICS = [
    "/wamv/sensors/gps/gps/fix",
    "/gps_track",
    "/wamv/sensors/imu/imu/data",
    "/obstacles/markers",
    "/detections",
    "/detections/inference_ms",
    "/race/state",
    "/race/progress",
    "/race/course",
    "/public/cameras/[a-z_]+/compressed",
    "/public/camera_stats",
    "/public/lidar",
]
NOTHING = ["^$"]  # matches no name: no publishing, services or parameters from outside


def generate_launch_description():
    """Build the launch description for the public bridge and camera nodes."""
    sim_time = {
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge_public",
                parameters=[
                    sim_time,
                    {
                        "port": 8766,
                        "capabilities": ["time"],
                        "topic_whitelist": PUBLIC_TOPICS,
                        "client_topic_whitelist": NOTHING,
                        "service_whitelist": NOTHING,
                        "param_whitelist": NOTHING,
                        # the bridge's own CPU/memory channel ignores topic_whitelist: turn it off
                        "sysinfo": False,
                        "remote_access": False,
                        # a slow viewer drops frames instead of piling up a backlog
                        "send_buffer_limit": 2_000_000,
                    },
                ],
                output="screen",
            ),
            # Wall time: the rate limits are there to protect the internet connection.
            Node(
                package="boat", executable="public_camera", name="public_camera", output="screen"
            ),
            Node(package="boat", executable="public_lidar", name="public_lidar", output="screen"),
        ]
    )
