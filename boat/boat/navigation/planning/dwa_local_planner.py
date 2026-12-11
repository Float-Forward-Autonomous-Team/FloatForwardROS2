"""DWA local planner node: follows the global path while avoiding moving objects.

It takes the place of the pass-through `local_planner` in the chain:

    global_planner --/planning/global_path--> dwa_local_planner --/planning/local_path--> guidance
    global_planner <--/planning/local_status-- dwa_local_planner <--/guidance/status-- guidance

Ten times a second it computes the dynamic window, simulates the candidate
commands, and publishes the best trajectory as the local path (algorithm in
`dwa.py`). 

"""

import math
import time
from dataclasses import replace

import numpy as np
import rclpy
from boat_interfaces.msg import NavigationStatus, TrackedObjectArray
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node

from boat.navigation.planning.dwa import (
    BoatState,
    CostWeights,
    DwaConfig,
    GridView,
    choose_best,
)
from boat.navigation.planning.dynamic_window import VelocityLimits, compute_dynamic_window
from boat.navigation.planning.path_geometry import crop_path, simplify_polyline
from boat.navigation.status import STATUS_QOS, StatusReporter
from boat.navigation.world_model.layers import clearance_cells

# Latched like every other path topic: guidance subscribes with TRANSIENT_LOCAL,
# and a latched subscriber cannot receive from a volatile publisher.
PATH_QOS = STATUS_QOS


class DwaLocalPlanner(Node):
    """Publish the best DWA trajectory as the local path, and report progress upwards."""

    def __init__(self):
        """Declare parameters, connect topics, and start the planning timer."""
        super().__init__("dwa_local_planner")

        # How often to plan, and how candidates are sampled from the dynamic window.
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("speed_samples", 7)
        self.declare_parameter("yaw_rate_samples", 15)
        self.declare_parameter("goal_tolerance_m", 2.0)


        self.declare_parameter("min_speed_mps", 0.0)
        self.declare_parameter("max_speed_mps", 1.5)
        self.declare_parameter("max_yaw_rate_radps", 1.59)
        self.declare_parameter("max_acceleration_mps2", 6.1)
        self.declare_parameter("max_deceleration_mps2", 6.5)
        self.declare_parameter("max_yaw_acceleration_radps2", 6.9)

        # DwaConfig and CostWeights fields (see dwa.py for what each means).
        defaults = DwaConfig()
        self.declare_parameter("horizon_s", defaults.horizon_s)
        self.declare_parameter("dt_s", defaults.dt)
        self.declare_parameter("inflation_radius_m", defaults.inflation_radius_m)
        self.declare_parameter("moving_margin_m", defaults.moving_margin_m)
        self.declare_parameter("clearance_cap_m", defaults.clearance_cap_m)
        for name, value in vars(CostWeights()).items():
            self.declare_parameter(f"weight_{name}", value)

        self.grid = None  # GridView, rebuilt when the static map changes
        self.frame = None
        self.odometry = None
        self.path = None  # global path as a list of (x, y)
        self.obstacles = []  # moving TrackedObjects
        self.obstacles_stamp = None  # when they were observed, in seconds
        self.guidance_status = None

        self.create_subscription(OccupancyGrid, "/world_model/static_map", self._on_map, PATH_QOS)
        self.create_subscription(Odometry, "/localization/odometry", self._on_odometry, 10)
        self.create_subscription(Path, "/planning/global_path", self._on_path, PATH_QOS)
        self.create_subscription(
            TrackedObjectArray, "/world_model/moving_objects", self._on_objects, 10
        )
        self.create_subscription(
            NavigationStatus, "/guidance/status", self._on_guidance_status, STATUS_QOS
        )
        self.path_pub = self.create_publisher(Path, "/planning/local_path", PATH_QOS)
        self.speed_pub = self.create_publisher(Float64, "/planning/local_speed", 10)
        self.status = StatusReporter(self, "/planning/local_status")
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self._tick)
        self.get_logger().info("DWA local planner started")

    

    def _on_map(self, message):
        info = message.info
        if len(message.data) != info.width * info.height:
            self.get_logger().warn("Ignoring a map whose data does not match its size")
            return
        cells = np.array(message.data, dtype=np.int8).reshape(info.height, info.width)
        self.grid = GridView(
            clearance_cells(cells), info.origin.position.x, info.origin.position.y, info.resolution
        )
        self.frame = message.header.frame_id

    def _on_odometry(self, message):
        self.odometry = message

    def _on_path(self, message):
        self.path = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]

    def _on_objects(self, message):
        self.obstacles = list(message.objects)
        self.obstacles_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def _on_guidance_status(self, message):
        self.guidance_status = message

    def _boat_state(self):
        """Convert the latest odometry into a BoatState."""
        pose = self.odometry.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        twist = self.odometry.twist.twist
        # angular.z stays 0 until sim_truth fills it in (see the odometry instructions).
        return BoatState(pose.position.x, pose.position.y, yaw, twist.linear.x, twist.angular.z)

    def _limits(self):
        """Read the boat limits into Amna's VelocityLimits."""
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        return VelocityLimits(
            min_speed=p("min_speed_mps"),
            max_speed=p("max_speed_mps"),
            min_yaw_rate=-p("max_yaw_rate_radps"),
            max_yaw_rate=p("max_yaw_rate_radps"),
            max_acceleration=p("max_acceleration_mps2"),
            max_deceleration=p("max_deceleration_mps2"),
            max_yaw_acceleration=p("max_yaw_acceleration_radps2"),
        )

    def _config(self):
        """Read the DwaConfig, weights included, from the parameters."""
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        weights = CostWeights(**{name: p(f"weight_{name}") for name in vars(CostWeights())})
        return DwaConfig(
            horizon_s=p("horizon_s"),
            dt=p("dt_s"),
            inflation_radius_m=p("inflation_radius_m"),
            moving_margin_m=p("moving_margin_m"),
            max_deceleration=p("max_deceleration_mps2"),
            clearance_cap_m=p("clearance_cap_m"),
            weights=weights,
        )

    

    def _publish_path(self, points, speed=0.0):
        """Publish (x, y) points as the local path; an empty list tells guidance to stop."""
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.frame or "map"
        for x, y in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)
        self.speed_pub.publish(Float64(data=float(speed)))

    # ----------------------------------------------------------------------------------
    # One planning step (yours)
    # ----------------------------------------------------------------------------------

    def _tick(self):
        """Plan once.
        """
        started = time.perf_counter()

        # 1. Wait for every input. An empty global path means the route was withdrawn:
        #    pass that on as an empty local path so guidance stops.
        if self.path is not None and not self.path:
            self._publish_path([])
            self.status.report(NavigationStatus.IDLE, None, "Global path withdrawn")
            return
        if self.grid is None or self.odometry is None or self.path is None:
            self.status.report(
                NavigationStatus.IDLE, None, "Waiting for static map, odometry and global path"
            )
            return

   
        start = self._boat_state()
        goal = self.path[-1]

        
        if math.dist((start.x, start.y), goal) <= self.get_parameter("goal_tolerance_m").value:
            self._publish_path([])
            self.status.report(NavigationStatus.SUCCEEDED, goal, "End of global path reached")
            return

    
        limits = self._limits()
        timestep = 1.0 / self.get_parameter("rate_hz").value
        try:
            window = compute_dynamic_window(start.speed, start.yaw_rate, timestep, limits)
        except ValueError:
            speed = min(max(start.speed, limits.min_speed), limits.max_speed)
            yaw_rate = min(max(start.yaw_rate, limits.min_yaw_rate), limits.max_yaw_rate)
            start = replace(start, speed=speed, yaw_rate=yaw_rate)
            try:
                window = compute_dynamic_window(start.speed, start.yaw_rate, timestep, limits)
            except ValueError as error:  # non-finite odometry: nothing sensible to plan
                self._publish_path([])
                self.status.report(NavigationStatus.BLOCKED, goal, f"Bad odometry: {error}")
                return
        commands = window.sample(
            self.get_parameter("speed_samples").value,
            self.get_parameter("yaw_rate_samples").value,
        )

        
        config = self._config()
        ahead_m = config.horizon_s * limits.max_speed + 10.0
        nearby = simplify_polyline(crop_path(self.path, (start.x, start.y), 5.0, ahead_m), 0.25)
        now = self.get_clock().now().nanoseconds * 1e-9
        best = choose_best(
            start,
            commands,
            self.grid,
            self.obstacles,
            self.obstacles_stamp or now,
            now,
            nearby,
            config,
        )

        
        if best is None:
            self._publish_path([])
            self.status.report(NavigationStatus.BLOCKED, goal, "No admissible trajectory")
        else:
            self._publish_path(best.points(), best.speed)
            self.status.report(NavigationStatus.ACTIVE, goal, "Following global path")

        elapsed = time.perf_counter() - started
        if elapsed > timestep:
            self.get_logger().warn(
                f"DWA tick took {elapsed * 1000:.0f} ms, longer than the "
                f"{timestep * 1000:.0f} ms period",
                throttle_duration_sec=5.0,
            )
        else:
            self.get_logger().debug(f"DWA tick took {elapsed * 1000:.1f} ms")


def main(args=None):
    """Run the DWA local planner until interrupted."""
    rclpy.init(args=args)
    node = DwaLocalPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

 
if __name__ == "__main__":
    main()
