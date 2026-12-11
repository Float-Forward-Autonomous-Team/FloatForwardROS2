"""Small geometry helpers for paths given as lists of (x, y) points."""

import math


def distance_to_polyline(point, polyline):
    """Return the shortest distance from a point to a polyline of (x, y) vertices."""
    if len(polyline) == 1:
        return math.dist(point, polyline[0])
    px, py = point
    best = math.inf
    for (ax, ay), (bx, by) in zip(polyline, polyline[1:]):
        dx, dy = bx - ax, by - ay
        length_squared = dx * dx + dy * dy
        t = 0.0
        if length_squared > 0:
            t = min(1.0, max(0.0, ((px - ax) * dx + (py - ay) * dy) / length_squared))
        best = min(best, math.hypot(px - (ax + t * dx), py - (ay + t * dy)))
    return best


def crop_path(path, point, behind_m, ahead_m):
    """Return the part of `path` from `behind_m` before to `ahead_m` after its vertex closest to `point`.

    Measured along the path. Always keeps at least two vertices when `path` has them,
    so callers can still treat the result as a polyline.
    """
    if len(path) < 2:
        return list(path)
    nearest = min(range(len(path)), key=lambda i: math.dist(path[i], point))
    start, travelled = nearest, 0.0
    while start > 0 and travelled < behind_m:
        travelled += math.dist(path[start - 1], path[start])
        start -= 1
    end, travelled = nearest, 0.0
    while end < len(path) - 1 and travelled < ahead_m:
        travelled += math.dist(path[end], path[end + 1])
        end += 1
    if start == end:  # nearest is the last vertex and nothing lies ahead
        start = max(0, end - 1)
    return list(path[start : end + 1])


def simplify_polyline(points, tolerance_m):
    """Drop vertices closer than `tolerance_m` to the line through their neighbours.

    Ramer-Douglas-Peucker. The first and last points are always kept. A grid path
    with one vertex per cell becomes a handful of segments, which keeps distance
    queries against it cheap.
    """
    points = list(points)
    if len(points) < 3:
        return points
    (x0, y0), (x1, y1) = points[0], points[-1]
    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy)
    worst, worst_index = -1.0, 0
    for index in range(1, len(points) - 1):
        px, py = points[index]
        if length == 0:
            distance = math.hypot(px - x0, py - y0)
        else:
            distance = abs(dy * (px - x0) - dx * (py - y0)) / length
        if distance > worst:
            worst, worst_index = distance, index
    if worst <= tolerance_m:
        return [points[0], points[-1]]
    left = simplify_polyline(points[: worst_index + 1], tolerance_m)
    return left[:-1] + simplify_polyline(points[worst_index:], tolerance_m)
