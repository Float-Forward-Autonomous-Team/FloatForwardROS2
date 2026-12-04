"""Turn the lidar point cloud into a small top-down scan for the public live page.

A full scan of the 16-beam lidar is about 30 000 points (roughly 1 MB), far too much to send
over the internet to every viewer. This node moves the points into the boat's frame, drops
the boat's own hull, keeps one point per grid cell and publishes at most a few scans a
second as sensor_msgs/PointCloud2 (x, y, z float32) on /public/lidar.
It only works while someone is subscribed.
"""

import math
import signal

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2

PUBLIC_TOPIC = "/public/lidar"
FIELDS = [
    PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
    for i, n in enumerate("xyz")
]


class PublicLidar(Node):
    """Republishes the lidar as a thinned, rate-limited cloud in the boat's frame."""

    def __init__(self):
        """Read the parameters; the mount defaults come from boat/config/wamv_two_cameras.yaml."""
        super().__init__("public_lidar")
        defaults = {
            "cloud_topic": "/wamv/sensors/lidars/lidar_wamv_sensor/points",
            "frame_id": "wamv/wamv/base_link",
            "rate_hz": 2.0,
            "mount_x": 0.7,  # m, lidar position on the boat (PLACEHOLDER: stock WAM-V mount)
            "mount_z": 1.8,
            "mount_pitch_deg": 8.0,
            "max_range": 60.0,  # m
            "min_height": -0.5,  # m above the boat's base frame; lower is water
            "max_height": 6.0,
            "hull_length": 5.4,  # m, a box around our own boat whose points are dropped
            "hull_width": 3.0,
            "cell": 0.4,  # m, one point per cell
            "max_points": 2000,
        }
        self.p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.period_ns = int(1e9 / self.p["rate_hz"])
        self.last_ns = 0
        self.pub = self.create_publisher(PointCloud2, PUBLIC_TOPIC, 1)
        self.create_subscription(
            PointCloud2, self.p["cloud_topic"], self.on_cloud, qos_profile_sensor_data
        )

    def on_cloud(self, msg):
        """Thin one scan and publish it if someone is watching and the rate allows it."""
        if self.pub.get_subscription_count() == 0:
            return
        now = self.get_clock().now().nanoseconds
        if now - self.last_ns < self.period_ns:
            return
        self.last_ns = now
        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        out = point_cloud2.create_cloud(msg.header, FIELDS, self.thin(pts))
        out.header.frame_id = self.p["frame_id"]
        self.pub.publish(out)

    def thin(self, pts):
        """Return the points in the boat's frame, without hull, water or duplicates per cell."""
        if len(pts) == 0:
            return np.zeros((0, 3), dtype=np.float32)
        p = self.p
        pitch = math.radians(p["mount_pitch_deg"])
        c, s = math.cos(pitch), math.sin(pitch)
        x = pts[:, 0] * c + pts[:, 2] * s + p["mount_x"]
        y = pts[:, 1]
        z = -pts[:, 0] * s + pts[:, 2] * c + p["mount_z"]
        hull = (np.abs(x) < p["hull_length"] / 2) & (np.abs(y) < p["hull_width"] / 2)
        keep = (
            ~hull
            & (np.hypot(x, y) < p["max_range"])
            & (z > p["min_height"])
            & (z < p["max_height"])
        )
        xyz = np.stack([x[keep], y[keep], z[keep]], axis=1).astype(np.float32)
        cells = np.floor(xyz[:, :2] / p["cell"]).astype(np.int64)
        _, first = np.unique(cells, axis=0, return_index=True)
        xyz = xyz[np.sort(first)]
        if len(xyz) > p["max_points"]:  # keep the nearest: they matter most
            xyz = xyz[np.argsort(np.hypot(xyz[:, 0], xyz[:, 1]))[: p["max_points"]]]
        return xyz


def main(args=None):
    """Start the public lidar node and spin until interrupted."""
    rclpy.init(args=args)
    node = PublicLidar()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # ros2 launch forwards Ctrl+C on top of the terminal's own; see gps_track.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
