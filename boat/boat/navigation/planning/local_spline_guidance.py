"""Publish a collision-checked spline and LOS targets for the vessel controller.

Guidance knows only the path it is given (``/planning/local_path``), not the
mission. It reports on ``/guidance/status`` whether it is following that path,
blocked, or at its end; the local planner decides what that means.
"""

import math

import numpy as np
import rclpy
from boat_interfaces.msg import NavigationStatus
from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker, MarkerArray

from boat.navigation.planning.path_smoothing import (
    generate_safe_spline,
    line_of_sight_target,
)
from boat.navigation.status import StatusReporter
from boat.navigation.world_model.layers import clearance_cells, passable_cells


def _build_path_visualization(route_points, spline_points, stamp, frame):
    markers = MarkerArray()
    paths = (
        ("global_path", 0, route_points, (1.0, 0.55, 0.0)),
        ("smoothed_spline", 1, spline_points, (0.0, 1.0, 0.2)),
    )
    for namespace, marker_id, points, color in paths:
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = frame
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if points else Marker.DELETE
        marker.pose.orientation.w = 1.0
        marker.pose.position.z = 0.05
        marker.scale.x = 0.15
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        marker.points = [Point(x=x, y=y, z=0.05) for x, y in points]
        markers.markers.append(marker)

    grid_points = Marker()
    grid_points.header.stamp = stamp
    grid_points.header.frame_id = frame
    grid_points.ns = "global_path_grid_points"
    grid_points.id = 2
    grid_points.type = Marker.SPHERE_LIST
    grid_points.action = Marker.ADD if route_points else Marker.DELETE
    grid_points.pose.orientation.w = 1.0
    grid_points.pose.position.z = 0.06
    grid_points.scale.x = 0.25
    grid_points.scale.y = 0.25
    grid_points.scale.z = 0.08
    grid_points.color.r = 1.0
    grid_points.color.g = 0.55
    grid_points.color.a = 1.0
    grid_points.points = [Point(x=x, y=y, z=0.06) for x, y in route_points]
    markers.markers.append(grid_points)
    return markers


class LocalSplineGuidance(Node):
    """Smooth the global route and publish a lookahead target for the controller."""

    def __init__(self):
        """Set up route, map and pose inputs with guidance outputs."""
        super().__init__("local_spline_guidance")
        self.declare_parameter("lookahead_distance_m", 10.0)
        self.declare_parameter("target_speed_mps", 1.0)
        self.declare_parameter("goal_tolerance_m", 1.0)
        self.declare_parameter("slowdown_distance_m", 10.0)
        # Must equal the global planner's inflation_radius_m; the demo launch sets both.
        self.declare_parameter("inflation_radius_m", 3.0)
        self.declare_parameter("simplify_path", True)
        self.declare_parameter("use_planner_speed", False)
        self.declare_parameter("update_rate_hz", 1.0)

        self.grid = None
        self.clearance = None
        self.passable = None
        self.odometry = None
        self.route = None
        self.last_status = None
        self.completed_goal = None
        self.planner_speed = None

        map_qos = QoSProfile(
            depth=1,  # keep only the last
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.create_subscription(OccupancyGrid, "/world_model/static_map", self._on_map, map_qos)
        self.create_subscription(Odometry, "/localization/odometry", self._on_odometry, 10)
        self.create_subscription(Path, "/planning/local_path", self._on_route, map_qos)
        self.create_subscription(Float64, "/planning/local_speed", self._on_planner_speed, 10)
        self.spline_pub = self.create_publisher(Path, "/planning/smoothed_path", map_qos)
        self.path_visualization_pub = self.create_publisher(
            MarkerArray, "/planning/path_visualization", map_qos
        )
        self.target_pub = self.create_publisher(PoseArray, "/guidance/target_position", 10)
        self.velocity_pub = self.create_publisher(Float64, "/guidance/target_velocity", 10)
        self.status = StatusReporter(self, "/guidance/status")
        self.create_timer(1.0 / self.get_parameter("update_rate_hz").value, self._update)

        self.get_logger().info(
            "Local spline guidance started; publishes controller targets, not actuator commands"
        )

    def _on_map(self, message):
        info = message.info
        if len(message.data) != info.width * info.height:
            self.get_logger().warn("Ignoring a map whose data does not match its size")
            return
        cells = np.array(message.data, dtype=np.int8).reshape(info.height, info.width)
        self.clearance = clearance_cells(cells)
        self.passable = None
        self.grid = message

    def _passable(self, inflation_radius):
        """Return the planner's passable mask for this map, rebuilt when the radius changes."""
        if self.passable is None or self.passable[0] != inflation_radius:
            mask = passable_cells(self.clearance, inflation_radius / self.grid.info.resolution)
            self.passable = (inflation_radius, mask)
        return self.passable[1]

    def _on_odometry(self, message):
        self.odometry = message

    def _on_route(self, message):
        self.route = message

    def _on_planner_speed(self, message):
        self.planner_speed = message.data

    def _path_end(self):
        """Return the last point of the current path, the goal guidance reports on."""
        if self.route is None or not self.route.poses:
            return None
        end = self.route.poses[-1].pose.position
        return (end.x, end.y)

    def _publish_empty(self, reason, state=NavigationStatus.BLOCKED):
        """Clear stale guidance when inputs, validation, or route planning fail."""
        self.status.report(state, self._path_end(), reason)
        stamp = self.get_clock().now().to_msg()
        frame = self.grid.header.frame_id if self.grid else "map"
        empty_path = Path()
        empty_path.header.stamp = stamp
        empty_path.header.frame_id = frame
        self.spline_pub.publish(empty_path)
        self.path_visualization_pub.publish(_build_path_visualization([], [], stamp, frame))

        target = PoseArray()
        target.header.stamp = stamp
        target.header.frame_id = frame
        self.target_pub.publish(target)
        self.velocity_pub.publish(Float64(data=0.0))
        if reason != self.last_status:
            self.get_logger().warn(reason)
            self.last_status = reason

    def _update(self):
        if self.grid is None or self.odometry is None or self.route is None:
            self._publish_empty(
                "Waiting for occupancy map, boat odometry, and local path", NavigationStatus.IDLE
            )
            return

        grid, odometry, route = self.grid, self.odometry, self.route
        frame = grid.header.frame_id
        if not frame or odometry.header.frame_id != frame or route.header.frame_id != frame:
            self._publish_empty("Map, boat pose, and local path must share one frame")
            return

        lookahead = self.get_parameter("lookahead_distance_m").value
        speed = self.get_parameter("target_speed_mps").value
        goal_tolerance = self.get_parameter("goal_tolerance_m").value
        slowdown_distance = self.get_parameter("slowdown_distance_m").value
        inflation_radius = self.get_parameter("inflation_radius_m").value

        if (
            not math.isfinite(lookahead)
            or lookahead <= 0
            or not math.isfinite(speed)
            or speed < 0
            or not math.isfinite(goal_tolerance)
            or goal_tolerance < 0
            or not math.isfinite(slowdown_distance)
            or slowdown_distance <= 0
            or not math.isfinite(inflation_radius)
            or inflation_radius < 0
        ):
            self._publish_empty(
                "Lookahead and slowdown distance must be positive; target speed and "
                "goal tolerance and inflation radius must be finite and non-negative"
            )
            return

        info = grid.info
        if not route.poses:
            self._publish_empty("Local path is empty", NavigationStatus.IDLE)
            return
        route_points = [(pose.pose.position.x, pose.pose.position.y) for pose in route.poses]
        spline = generate_safe_spline(
            route_points,
            self._passable(inflation_radius),
            info.origin.position.x,
            info.origin.position.y,
            info.resolution,
            simplify=self.get_parameter("simplify_path").value,
        )
        if not spline:
            self._publish_empty("No collision-free smoothed path exists")
            return

        boat = odometry.pose.pose.position
        goal = route.poses[-1].pose.position
        goal_point = (goal.x, goal.y)
        if (
            self.completed_goal is not None
            and math.dist(goal_point, self.completed_goal) > info.resolution
        ):
            self.completed_goal = None

        stamp = self.get_clock().now().to_msg()
        smoothed_path = Path()
        smoothed_path.header.stamp = stamp
        smoothed_path.header.frame_id = frame
        for index, (x, y) in enumerate(spline):
            pose = PoseStamped()
            pose.header = smoothed_path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            next_index = min(index + 1, len(spline) - 1)
            previous_index = max(index - 1, 0)
            path_yaw = math.atan2(
                spline[next_index][1] - spline[previous_index][1],
                spline[next_index][0] - spline[previous_index][0],
            )
            pose.pose.orientation.z = math.sin(path_yaw * 0.5)
            pose.pose.orientation.w = math.cos(path_yaw * 0.5)
            smoothed_path.poses.append(pose)
        self.spline_pub.publish(smoothed_path)
        self.path_visualization_pub.publish(
            _build_path_visualization(route_points, spline, stamp, frame)
        )

        goal_distance = math.hypot(goal.x - boat.x, goal.y - boat.y)
        if self.completed_goal is not None or goal_distance <= goal_tolerance:
            self.completed_goal = goal_point
            target = PoseArray()
            target.header.stamp = stamp
            target.header.frame_id = frame
            self.target_pub.publish(target)
            self.velocity_pub.publish(Float64(data=0.0))
            self.status.report(NavigationStatus.SUCCEEDED, goal_point, "End of path reached")
            if self.last_status != "goal_reached":
                self.get_logger().info("End of path reached; publishing stop target")
                self.last_status = "goal_reached"
            return

        target_result = line_of_sight_target(spline, boat.x, boat.y, lookahead)
        if target_result is None:
            self._publish_empty("Could not select an LOS target from the smoothed route")
            return
        (target_x, target_y), target_yaw = target_result

        target = PoseArray()
        target.header.stamp = stamp
        target.header.frame_id = frame
        pose = Pose()
        pose.position.x = target_x
        pose.position.y = target_y
        pose.orientation.z = math.sin(target_yaw * 0.5)
        pose.orientation.w = math.cos(target_yaw * 0.5)
        target.poses.append(pose)
        self.target_pub.publish(target)

        if self.get_parameter("use_planner_speed").value:
            # The DWA chose this speed and checked it is safe; it also handles
            # stopping at the real goal, so no slowdown here.
            target_speed = self.planner_speed if self.planner_speed is not None else 0.0
        else:
            target_speed = speed * min(1.0, goal_distance / slowdown_distance)
        
        self.velocity_pub.publish(Float64(data=float(target_speed)))
        self.status.report(NavigationStatus.ACTIVE, goal_point, "Following path")
        if self.last_status != "publishing":
            self.get_logger().info(
                f"Publishing validated spline ({len(spline)} samples) and LOS guidance"
            )
            self.last_status = "publishing"


def main(args=None):
    """Run the local spline guidance node until interrupted."""
    rclpy.init(args=args)
    node = LocalSplineGuidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
