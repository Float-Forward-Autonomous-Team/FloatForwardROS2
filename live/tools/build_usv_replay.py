"""Turn a short USV-01 recording into the replay the public page loops while the boat is offline.

Reads a rosbag2 (MCAP) recorded with `make record`, keeps only what the public page
shows, thins each topic to the rate the page needs, and writes:
  live/data/usv01/replay.json         timed messages, in the shape the page's handlers expect
  live/data/usv01/<camera>/NNNN.jpg   camera frames, downscaled

The replay runs on the boat's clock (the GPS stamps), not on the recording computer's: the
simulator is slower than real time on a laptop, and the page must show the boat at its true
speed. With a race in the recording, only the race is kept, from the countdown to the finish.

Runs inside the container, where rosbag2_py and Pillow are installed:
  python3 live/tools/build_usv_replay.py <bag folder> [output folder]
"""

import json
import math
import shutil
import sys
from io import BytesIO
from pathlib import Path

import numpy as np
import rosbag2_py
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

GPS = "/wamv/sensors/gps/gps/fix"
TRACK = "/gps_track"
IMU = "/wamv/sensors/imu/imu/data"
OBSTACLES = "/obstacles/markers"
DETECTIONS = "/detections"
INFERENCE = "/detections/inference_ms"
RACE = "/race/state"
PROGRESS = "/race/progress"
COURSE = "/race/course"
CAMERA_STATS = "/public/camera_stats"
LIDAR = "/public/lidar"
CAMERA_PREFIX = "/public/cameras/"

# minimum seconds between kept messages, per topic
MIN_STEP_S = {
    GPS: 0.2,
    TRACK: 5.0,
    IMU: 0.1,
    OBSTACLES: 0.3,
    DETECTIONS: 0.2,
    INFERENCE: 0.5,
    PROGRESS: 0.5,
    COURSE: 5.0,
    CAMERA_STATS: 1.0,
    LIDAR: 1.0,
}
LIDAR_POINTS = 600  # nearest points kept per scan in the replay, to keep replay.json small
TAIL_S = 4.0  # kept after the finish
FRAME_STEP_S = 0.5  # camera frames per second in the replay: 2
FRAME_WIDTH = 480
FRAME_QUALITY = 65


def r(x, digits=3):
    """Round a float for a smaller file."""
    return round(float(x), digits)


def stamp(header):
    """Return a header stamp as the dict the page reads."""
    return {"sec": header.stamp.sec, "nanosec": header.stamp.nanosec}


def color(c):
    """Return a std_msgs/ColorRGBA as a dict."""
    return {"r": r(c.r), "g": r(c.g), "b": r(c.b), "a": r(c.a)}


def slim_marker(m):
    """Return what the page reads of one obstacle marker: a label's text, or place and colour."""
    if m.ns == "label":
        return {"id": m.id, "ns": m.ns, "text": m.text}
    p = m.pose.position
    rgb = {k: r(getattr(m.color, k), 2) for k in "rgb"}
    place = {"position": {"x": r(p.x, 2), "y": r(p.y, 2)}}
    return {"id": m.id, "ns": m.ns, "pose": place, "color": rgb}


def slim(topic, msg):
    """Return only the fields of msg that the live page reads."""
    if topic == GPS:
        return {
            "header": {"stamp": stamp(msg.header)},
            "latitude": r(msg.latitude, 8),
            "longitude": r(msg.longitude, 8),
        }
    if topic == TRACK:
        track = json.loads(msg.geojson)
        points = track["geometry"]["coordinates"]  # 0.5 m apart: every other one is enough
        points = points[:-1:2] + points[-1:]
        track["geometry"]["coordinates"] = [[r(lon, 7), r(lat, 7)] for lon, lat in points]
        return {"geojson": json.dumps(track, separators=(",", ":"))}
    if topic == IMU:
        q = msg.orientation
        return {"orientation": {"x": r(q.x, 4), "y": r(q.y, 4), "z": r(q.z, 4), "w": r(q.w, 4)}}
    if topic == OBSTACLES:
        return {"markers": [slim_marker(m) for m in msg.markers]}
    if topic == DETECTIONS:
        return {
            "points": [
                {
                    "points": [{"x": r(p.x, 1), "y": r(p.y, 1)} for p in shape.points],
                    "outline_color": color(shape.outline_color),
                }
                for shape in msg.points
            ],
            "texts": [
                {"text": t.text, "position": {"x": r(t.position.x, 1), "y": r(t.position.y, 1)}}
                for t in msg.texts
            ],
        }
    if topic == INFERENCE:
        return {"data": r(msg.data, 2)}
    if topic in (PROGRESS, CAMERA_STATS):
        return {"data": msg.data}
    if topic == COURSE:
        return {"geojson": msg.geojson}
    if topic == LIDAR:  # a flat [x0, y0, x1, y1, ...] list in the boat's frame: the page draws it
        xy = point_cloud2.read_points_numpy(msg, field_names=("x", "y"), skip_nans=True)
        xy = xy[np.argsort(np.hypot(xy[:, 0], xy[:, 1]))[:LIDAR_POINTS]]
        return {"xy": [r(v, 1) for v in xy.ravel()]}
    return None


def shrink_jpeg(data):
    """Return the JPEG scaled down to FRAME_WIDTH and re-encoded."""
    img = Image.open(BytesIO(bytes(data))).convert("RGB")
    if img.width > FRAME_WIDTH:
        height = round(img.height * FRAME_WIDTH / img.width)
        img = img.resize((FRAME_WIDTH, height), Image.BILINEAR)
    out = BytesIO()
    img.save(out, format="JPEG", quality=FRAME_QUALITY)
    return out.getvalue()


def race_window(reader, types):
    """Return the (start, end) of the race in boat time; None if the bag has no race.

    Reads the whole bag. end is infinite when the recording stops before the finish.
    """
    if RACE not in types:
        return None
    now = start = None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == GPS:
            now = boat_time(deserialize_message(data, types[GPS]))
        elif topic == RACE and now is not None:
            state = deserialize_message(data, types[RACE]).data
            if start is None and state.startswith(("COUNTDOWN", "RACING")):
                start = now
            elif start is not None and state.startswith("FINISHED"):
                return start, now + TAIL_S
    if start is None:
        return None
    print("warning: the recording stops before the finish")
    return start, math.inf


def boat_time(fix):
    """Return a fix's time in seconds."""
    return fix.header.stamp.sec + fix.header.stamp.nanosec * 1e-9


def open_bag(bag):
    """Open the bag; return its reader and the message type of each topic."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    return reader, {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}


def main(bag, out_dir):
    """Read the bag and write the replay JSON and camera frames."""
    window = race_window(*open_bag(bag))
    start, end = window or (-math.inf, math.inf)
    reader, types = open_bag(bag)

    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True)

    now = None
    race = None
    last = {}
    messages = []
    frames = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == GPS:
            now = boat_time(deserialize_message(data, types[GPS]))
            if start == -math.inf:  # no race: everything from the first fix
                start = now
        if now is None or not start <= now <= end:
            continue
        t = now - start
        if topic == RACE:
            state = deserialize_message(data, types[RACE]).data
            if state != race:  # published at 10 Hz, kept when it changes
                race = state
                messages.append([r(t, 2), RACE, {"data": state}])
            continue
        is_camera = topic.startswith(CAMERA_PREFIX)
        step = FRAME_STEP_S if is_camera else MIN_STEP_S.get(topic)
        if step is None or (topic in last and t - last[topic] < step):
            continue
        msg = deserialize_message(data, types[topic])
        if is_camera:
            name = topic[len(CAMERA_PREFIX) :].split("/")[0]
            index = len(frames.setdefault(name, []))
            path = Path(name) / f"{index:04d}.jpg"
            (out_dir / name).mkdir(exist_ok=True)
            (out_dir / path).write_bytes(shrink_jpeg(msg.data))
            frames[name].append([r(t, 2), path.as_posix()])
        else:
            messages.append([r(t, 2), topic, slim(topic, msg)])
        last[topic] = t

    if not messages:
        sys.exit("No public topics in this recording; was `make slalom` running?")
    duration = max(m[0] for m in messages)
    replay = {"duration": r(duration, 2), "messages": messages, "frames": frames}
    (out_dir / "replay.json").write_text(json.dumps(replay, separators=(",", ":")) + "\n")

    size = sum(f.stat().st_size for f in out_dir.rglob("*") if f.is_file())
    counts = ", ".join(f"{name}: {len(f)} frames" for name, f in frames.items()) or "no camera"
    print(f"{duration:.0f} s, {len(messages)} messages, {counts}, {size / 1e6:.1f} MB")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(Path(sys.argv[1]), Path(sys.argv[2] if len(sys.argv) > 2 else "live/data/usv01"))
