"""Run the AI Class races one after another and show each in Foxglove: `make races`.

The races and their order come from the `races` parameter (all four by default: slalom,
figure of 8, docking, sprint). The day's logic is plain Python in race_logic.py; this
node feeds it GPS and IMU, sends its engine commands, puts the courses into Gazebo and
publishes everything Foxglove and the public page show. The boat follows each course's
known buoy positions; it does not look for them with its cameras or lidar yet.

Topics, for the race being run:
  race/state, race/progress, race/course, race/markers, race/scoreboard, race/<number>
and for each race, whether it is next, running or over:
  race/<name>/scoreboard, race/<name>/markers, race/<name>/course, race/<name>/result
plus race/summary (one table of every race) and race/result (all results, at the end).

Frames: race_map (the boat at the first GPS fix) and race_<name> under it, one per race.
Times are simulation time.
"""

import json
import math
import signal

import rclpy
from foxglove_msgs.msg import GeoJSON
from geometry_msgs.msg import Point, TransformStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage, Imu, NavSatFix
from std_msgs.msg import Float64, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from boat.race_courses import BUOY_LOOKS, GREY, RACES, WALL_HEIGHT, WALL_THICKNESS
from boat.race_logic import COMMON, DEFAULTS, DONE, RACING, UP_NEXT, RaceDay
from boat.scoreboard import draw_scoreboard, draw_summary
from boat.slalom_course import Anchor

MAP_FRAME = "race_map"
BOAT_FRAME = "wamv/wamv/base_link"
BLUE, RED, YELLOW, GREEN = (0.2, 0.5, 1.0), (0.95, 0.2, 0.2), (1.0, 0.8, 0.1), (0.1, 0.75, 0.25)
HEX = {"pylon": "#ff7f0e", "end": "#1abf40", "mark": "#ff7f0e", "entry": "#ff7f0e"}
HEX["target"] = "#1abf40"
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
NUMBERS = ("elapsed", "speed_kn", "heading_deg", "next_gate_m", "passed", "missed", "touched")
WALL_NAMES = ("berth_quay", "berth_port", "berth_starboard")


def buoy_names(run):
    """Return a Gazebo and marker name for every buoy of a race, unique over the day."""
    if run.name == "slalom":
        return [
            "end_buoy" if role == "end" else f"buoy_{i + 1}"
            for i, (_, _, role, _) in enumerate(run.course.buoys)
        ]
    return {
        "figure8": ["mark_a", "mark_b"],
        "docking": ["entry_port", "entry_starboard", "turn_mark"],
        "sprint": ["sprint_buoy"],
    }[run.name]


def frame_of(run):
    """Return the TF frame of a race's course."""
    return f"race_{run.name}"


class RaceDayNode(Node):
    """Feeds the race day with sensor data, drives the boat and publishes the races."""

    def __init__(self):
        """Read the parameters and prepare the races; the boat waits for GPS and IMU."""
        super().__init__("race_day")
        names = self.declare_parameter("races", "all").value
        names = list(RACES) if names.strip() in ("", "all") else names.replace(" ", "").split(",")
        common = {k: self.declare_parameter(k, v).value for k, v in COMMON.items()}
        races = {
            race: {k: self.declare_parameter(f"{race}.{k}", v).value for k, v in values.items()}
            for race, values in DEFAULTS.items()
        }
        self.gps_x = self.declare_parameter("gps_x", -0.85).value
        self.sensor_timeout = self.declare_parameter("sensor_timeout", 2.0).value
        self.spawn_buoys = self.declare_parameter("spawn_buoys", True).value
        self.day = RaceDay(names, common, races)
        self.get_logger().info(f"race day: {', '.join(r.title for r in self.day.runs)}")

        self.anchor = None  # race_map in the world, set at the first fix
        self.yaw0 = 0.0
        self.fix = self.imu = None
        self.fix_time = self.imu_time = -math.inf
        self.yaw = 0.0  # IMU heading, 0 = east, anticlockwise
        self.stale = False
        self.release_ticks = 20
        self.day_published = False
        self.gazebo = None  # connected once the world exists, see start_day
        self.frames = []  # static transforms of the placed courses

        self.thrust_pub = self.create_publisher(Float64, "/wamv/thrusters/main/thrust", 10)
        self.steer_pub = self.create_publisher(Float64, "/wamv/thrusters/main/pos", 10)
        self.state_pub = self.create_publisher(String, "race/state", 10)
        self.progress_pub = self.create_publisher(String, "race/progress", 10)
        self.result_pub = self.create_publisher(String, "race/result", LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, "race/markers", 10)
        self.geo_pub = self.create_publisher(GeoJSON, "race/course", 10)
        self.board_pub = self.create_publisher(CompressedImage, "race/scoreboard", 1)
        self.summary_pub = self.create_publisher(CompressedImage, "race/summary", 1)
        self.numbers = {n: self.create_publisher(Float64, f"race/{n}", 10) for n in NUMBERS}
        self.per_race = {
            run.name: {
                "board": self.create_publisher(CompressedImage, f"race/{run.name}/scoreboard", 1),
                "markers": self.create_publisher(MarkerArray, f"race/{run.name}/markers", 10),
                "course": self.create_publisher(GeoJSON, f"race/{run.name}/course", 10),
                "result": self.create_publisher(String, f"race/{run.name}/result", LATCHED),
            }
            for run in self.day.runs
        }
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)

        self.create_subscription(
            NavSatFix, "/wamv/sensors/gps/gps/fix", self.on_fix, qos_profile_sensor_data
        )
        self.create_subscription(
            Imu, "/wamv/sensors/imu/imu/data", self.on_imu, qos_profile_sensor_data
        )
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.publish_courses)
        self.create_timer(0.5, self.publish_boards)
        # On wall time: simulation time stands still until the world has loaded.
        self.create_timer(5.0, self.report_waiting, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info("waiting for GPS, IMU and the boat's position")

    def now(self):
        """Return the current (simulation) time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, msg):
        """Keep the latest heading (0 = east, anticlockwise) and turn rate."""
        q = msg.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))
        self.imu = msg
        self.imu_time = self.now()

    def on_fix(self, msg):
        """Turn a GPS fix into the boat's race_map pose and pass it to the race day."""
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return
        self.fix = msg
        self.fix_time = self.now()
        if self.anchor is None or self.imu is None:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        run = self.day.current
        before = run.referee.index if run is not None and run.referee else 0
        x, y, heading = self.boat_pose(msg)
        self.day.on_pose(x, y, heading, stamp)
        if run is not None and run.referee is not None and run.state == RACING:
            for gate in run.referee.gates[before : run.referee.index]:
                if not gate.scored:
                    continue
                verdict = "MISSED" if gate.name in run.referee.missed else "ok"
                self.get_logger().info(
                    f"{run.title} {run.referee.elapsed(stamp):6.1f} s  {gate.name}: {verdict}"
                )

    def boat_pose(self, fix):
        """Return the race_map pose (x, y, heading) of the boat's centre from its antenna."""
        x, y = self.anchor.to_course(fix.latitude, fix.longitude)
        heading = math.atan2(math.sin(self.yaw - self.yaw0), math.cos(self.yaw - self.yaw0))
        return x - self.gps_x * math.cos(heading), y - self.gps_x * math.sin(heading), heading

    def start_day(self):
        """Anchor race_map at the boat as soon as GPS, IMU and (in simulation) Gazebo are known."""
        if self.spawn_buoys and self.gazebo is None:
            from boat.gz_buoys import GazeboCourse  # not available on a real boat

            try:
                self.gazebo = GazeboCourse()
            except RuntimeError as error:
                self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return
        if self.fix is None or self.imu is None:
            return
        if self.gazebo is not None and self.gazebo.boat is None:
            return
        # The GPS antenna is off-centre: anchor at the boat's centre instead.
        rough = Anchor(self.fix.latitude, self.fix.longitude, self.yaw)
        lat, lon = rough.to_gps(-self.gps_x, 0.0)
        self.yaw0 = self.yaw
        self.anchor = Anchor(lat, lon, self.yaw)
        self.get_logger().info(f"race area anchored at {lat:.6f}, {lon:.6f}")

    def report_waiting(self):
        """Say what the race day is still waiting for."""
        if self.anchor is not None:
            return
        missing = [n for n, v in (("GPS", self.fix), ("IMU", self.imu)) if v is None]
        if missing:
            self.get_logger().info(
                f"waiting for {' and '.join(missing)}: is the boat in the simulator yet? "
                "(the first start after `make down` downloads the world)"
            )

    def tick(self):
        """Run the race day at 10 Hz and publish the dashboard values."""
        now = self.now()
        if self.anchor is None:
            self.start_day()
            self.send(0.0, 0.0)
            return
        stale = now - min(self.fix_time, self.imu_time) > self.sensor_timeout
        if stale != self.stale:
            self.stale = stale
            self.get_logger().warning("sensors lost, engine stopped" if stale else "sensors back")
        if stale:
            self.send(0.0, 0.0)
        else:
            self.send(*self.day.command(self.imu.angular_velocity.z, now))
        if self.day.released and self.gazebo is not None and self.release_ticks > 0:
            # Repeated, because Gazebo needs a moment to notice the publisher.
            self.gazebo.release()
            self.release_ticks -= 1
        while self.day.placed:
            self.place(self.day.placed.pop(0))
        while self.day.finished:
            run = self.day.finished.pop(0)
            text = json.dumps(run.result)
            self.per_race[run.name]["result"].publish(String(data=text))
            self.get_logger().info(f"{run.title} over: {text}")
        if self.day.phase == DONE and not self.day_published:
            self.day_published = True
            self.result_pub.publish(String(data=json.dumps(self.day.results())))
            self.get_logger().info("race day over")
        self.publish_status(now)

    def place(self, run):
        """Publish a new course's frame and put its buoys and berth into Gazebo."""
        ox, oy = run.frame.x, run.frame.y
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = MAP_FRAME, frame_of(run)
        t.transform.translation.x, t.transform.translation.y = ox, oy
        t.transform.rotation.z = math.sin(run.frame.yaw / 2.0)
        t.transform.rotation.w = math.cos(run.frame.yaw / 2.0)
        self.frames.append(t)
        self.static_tf.sendTransform(self.frames)
        lat, lon = self.anchor.to_gps(ox, oy)
        bearing = f", bearing {run.bearing_deg:+.0f} deg" if run.name == "sprint" else ""
        self.get_logger().info(f"{run.title} placed at {lat:.6f}, {lon:.6f}{bearing}")
        if self.gazebo is not None and not self.spawn(run):
            self.get_logger().error(f"Gazebo refused some of the {run.title} course")

    def spawn(self, run):
        """Put a course into Gazebo, after taking the earlier ones out; True if all worked."""
        if self.gazebo.boat is None:
            return False
        bx, by = self.gazebo.boat
        # Gazebo's world is east/north; race_map is turned by yaw0 from it.
        here = self.anchor.to_enu(self.day.x, self.day.y)

        def world(cx, cy):
            east, north = self.anchor.to_enu(*run.frame.to_map(cx, cy))
            return bx + east - here[0], by + north - here[1]

        self.gazebo.remove_old()
        ok = True
        for name, (x, y, role, radius) in zip(buoy_names(run), run.course.buoys, strict=True):
            height, colour = BUOY_LOOKS[role]
            ok &= self.gazebo.spawn(name, *world(x, y), radius, colour, height)
        for name, (x0, y0, x1, y1) in zip(WALL_NAMES, run.course.walls, strict=False):
            length = math.hypot(x1 - x0, y1 - y0) + WALL_THICKNESS
            yaw = self.yaw0 + run.frame.yaw + math.atan2(y1 - y0, x1 - x0)
            size = (length, WALL_THICKNESS, WALL_HEIGHT)
            ok &= self.gazebo.spawn_box(
                name, *world((x0 + x1) / 2, (y0 + y1) / 2), yaw, size, GREY
            )
        return ok

    def send(self, thrust, steer):
        """Publish one thrust (N) and one engine angle (rad)."""
        self.thrust_pub.publish(Float64(data=float(thrust)))
        self.steer_pub.publish(Float64(data=float(steer)))

    def publish_status(self, now):
        """Publish the state, the current race's numbers and the boat's place in race_map."""
        label = "STOPPED: no GPS or IMU" if self.stale else self.day.label()
        self.state_pub.publish(String(data=label))
        run = self.shown()
        if run is not None:
            for name, value in self.day.values(run, now).items():
                self.numbers[name].publish(Float64(data=float(value)))
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = MAP_FRAME, BOAT_FRAME
        t.transform.translation.x, t.transform.translation.y = self.day.x, self.day.y
        t.transform.rotation.z = math.sin(self.day.yaw / 2.0)
        t.transform.rotation.w = math.cos(self.day.yaw / 2.0)
        self.tf.sendTransform(t)

    def shown(self):
        """Return the race the flat race/... topics show: the current one, else the last."""
        return self.day.current or self.day.runs[-1]

    def extra(self, run, values):
        """Return the race's own scoreboard cells."""
        result = run.result or {}
        if run.name == "figure8":
            mean = result.get("off_line_mean_m")
            if mean is None and run.off_count:
                mean = run.off_sum / run.off_count
            return [("OFF LINE", "-" if mean is None else f"{mean:.1f} m", None)]
        if run.name == "docking":
            error = result.get("berth_error_m")
            if error is None and run.course is not None:
                error = math.dist(run.course.stop[:2], (run.x, run.y))
            good = None if run.result is None else run.status == "finished"
            return [("BERTH", "-" if error is None else f"{error:.1f} m", good)]
        if run.name == "sprint":
            return [("BEARING", "-" if run.course is None else f"{run.bearing_deg:+.0f}°", None)]
        return []

    def publish_boards(self):
        """Publish every race's scoreboard, the current one and the summary, twice a second."""
        if self.anchor is None:
            return
        now = self.now()
        stamp = self.get_clock().now().to_msg()
        rows = []
        for run in self.day.runs:
            values = self.day.values(run, now)
            extra = self.extra(run, values)
            image = draw_scoreboard(run.label(), values, run.gates or 0, extra)
            self.per_race[run.name]["board"].publish(self.jpeg(image, stamp))
            if run is self.shown():
                label = "STOPPED: no GPS or IMU" if self.stale else self.day.label()
                image = draw_scoreboard(label, values, run.gates or 0, extra)
                self.board_pub.publish(self.jpeg(image, stamp))
                self.publish_progress(run, values)
            started = run.state != UP_NEXT
            rows.append(
                (
                    run.title,
                    run.label(),
                    f"{values['elapsed']:.1f} s" if started else "-",
                    f"{int(values['passed'])} / {run.gates}" if started and run.gates else "-",
                    int(values["touched"]),
                    " ".join(f"{label} {text}" for label, text, _ in extra if text != "-"),
                )
            )
        title = f"RACE DAY   {self.day.label()}"
        self.summary_pub.publish(self.jpeg(draw_summary(title, rows), stamp))

    def jpeg(self, data, stamp):
        """Wrap JPEG bytes in a message."""
        msg = CompressedImage(format="jpeg")
        msg.header.stamp = stamp
        msg.header.frame_id = "race_scoreboard"
        msg.data = data
        return msg

    def publish_progress(self, run, values):
        """Publish the current race's figures for the public page as one JSON string."""
        off = run.off_count
        progress = {
            "race": run.name,
            "title": run.title,
            "state": run.state,
            "elapsed_s": round(values["elapsed"], 2),
            "gates": run.gates,
            "passed": int(values["passed"]),
            "missed": int(values["missed"]),
            "touched": int(values["touched"]),
            "off_line_m": None if run.off_line is None else round(run.off_line, 2),
            "off_line_mean_m": round(run.off_sum / off, 2) if off else None,
            "off_line_max_m": round(run.off_max, 2) if off else None,
        }
        self.progress_pub.publish(String(data=json.dumps(progress)))

    def publish_courses(self):
        """Publish every placed course for the 3D and Map panels, once a second."""
        if self.anchor is None:
            return
        for run in self.day.runs:
            if run.course is None:
                continue
            markers = MarkerArray(markers=self.markers(run))
            geojson = GeoJSON(geojson=json.dumps(self.geojson(run)))
            self.per_race[run.name]["markers"].publish(markers)
            self.per_race[run.name]["course"].publish(geojson)
            if run is self.shown():
                self.marker_pub.publish(markers)
                self.geo_pub.publish(geojson)

    def markers(self, run):
        """Return a race's buoys, berth, lines and track, in its own frame."""
        frame = frame_of(run)
        out = []
        for i, (x, y, role, radius) in enumerate(run.course.buoys):
            height, colour = BUOY_LOOKS[role]
            m = self.marker(
                frame, "buoys", i, Marker.CYLINDER, RED if i in run.touched else colour
            )
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, height / 2.0 - 0.2
            m.scale.x = m.scale.y = 2.0 * radius
            m.scale.z = height
            out.append(m)
        for i, (x0, y0, x1, y1) in enumerate(run.course.walls):
            m = self.marker(frame, "berth", i, Marker.CUBE, RED if run.walls_touched else GREY)
            m.pose.position.x, m.pose.position.y = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            m.pose.position.z = WALL_HEIGHT / 2.0 - 0.2
            half = math.atan2(y1 - y0, x1 - x0) / 2.0
            m.pose.orientation.z, m.pose.orientation.w = math.sin(half), math.cos(half)
            m.scale.x = math.hypot(x1 - x0, y1 - y0) + WALL_THICKNESS
            m.scale.y, m.scale.z = WALL_THICKNESS, WALL_HEIGHT
            out.append(m)
        out.append(self.line(frame, "planned", run.course.path, BLUE, 0.15))
        start = run.course.gates[0].x
        out.append(self.line(frame, "start", [(start, -6.0), (start, 6.0)], YELLOW, 0.3))
        if run.course.target is not None:
            tx, ty = run.course.target
            r = run.course.finish_radius
            ring = [
                (tx + r * math.cos(a * math.pi / 18), ty + r * math.sin(a * math.pi / 18))
                for a in range(37)
            ]
            out.append(self.line(frame, "finish", ring, GREEN, 0.2))
        if len(run.track) > 1:
            out.append(self.line(frame, "track", run.track, RED, 0.25))
        gate = run.referee.next_gate() if run.state == RACING else None
        m = self.line(frame, "next", [(gate.x, -5.0), (gate.x, 5.0)] if gate else [], GREEN, 0.2)
        if gate is None:
            m.action = Marker.DELETE
        out.append(m)
        return out

    def marker(self, frame, ns, i, kind, color):
        """Return a marker in a course frame."""
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, i, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 1.0
        return m

    def line(self, frame, ns, points, color, width):
        """Return a line marker through the points."""
        m = self.marker(frame, ns, 0, Marker.LINE_STRIP, color)
        m.scale.x = width
        m.points = [Point(x=float(x), y=float(y), z=0.1) for x, y in points]
        return m

    def geojson(self, run):
        """Return a race's course as GeoJSON features for the Map panel."""

        def lonlat(points):
            return [
                tuple(reversed(self.anchor.to_gps(*run.frame.to_map(x, y)))) for x, y in points
            ]

        def feature(kind, coordinates, name, color):
            return {
                "type": "Feature",
                "geometry": {"type": kind, "coordinates": coordinates},
                "properties": {"name": name, "style": {"color": color, "weight": 3}},
            }

        start = run.course.gates[0].x
        features = [
            feature("LineString", lonlat(run.course.path[::4]), "planned line", "#3380ff"),
            feature("LineString", lonlat([(start, -6.0), (start, 6.0)]), "start", "#ffcc1a"),
        ]
        for wall in run.course.walls:
            features.append(
                feature("LineString", lonlat([wall[:2], wall[2:]]), "berth", "#8c8c99")
            )
        for name, (x, y, role, _) in zip(buoy_names(run), run.course.buoys, strict=True):
            features.append(feature("Point", lonlat([(x, y)])[0], name, HEX[role]))
        return {"type": "FeatureCollection", "features": features}


def main(args=None):
    """Run the race day; on Ctrl+C or SIGTERM, stop the engine before exiting."""
    # Handle signals ourselves: rclpy's default handler shuts the context down
    # first, which would make the final stop command impossible to publish.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = RaceDayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # ros2 launch forwards Ctrl+C on top of the terminal's own, so a second
        # SIGINT can land mid-cleanup; ignore it so shutdown finishes quietly.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.send(0.0, 0.0)
        node.get_logger().info("engine stopped")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
