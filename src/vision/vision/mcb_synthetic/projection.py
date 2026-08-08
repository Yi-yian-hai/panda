"""Pure-Python rigid projection and minimum-area image OBB geometry."""

import math

from .types import ProjectionResult, rotate_point


def _point2(point):
    values = tuple(float(value) for value in point)
    if len(values) != 2 or not all(math.isfinite(value) for value in values):
        raise ValueError('2D points must contain finite xy values')
    return values


def transform_points(points, transform):
    matrix = tuple(tuple(float(value) for value in row) for row in transform)
    if len(matrix) != 4 or any(len(row) != 4 for row in matrix):
        raise ValueError('transform must be 4x4')
    if not all(math.isfinite(value) for row in matrix for value in row):
        raise ValueError('transform must be finite')
    transformed = []
    for point in points:
        point = tuple(float(value) for value in point)
        if len(point) != 3 or not all(math.isfinite(value) for value in point):
            raise ValueError('3D points must be finite xyz values')
        homogeneous = point + (1.0,)
        output = tuple(sum(matrix[row][col] * homogeneous[col] for col in range(4)) for row in range(4))
        if abs(output[3]) <= 1e-12:
            raise ValueError('homogeneous transform produced zero scale')
        transformed.append(tuple(output[index] / output[3] for index in range(3)))
    return tuple(transformed)


def convex_hull(points):
    unique = sorted(set(_point2(point) for point in points))
    if len(unique) < 3:
        raise ValueError('convex hull requires at least three unique points')

    def cross(origin, a, b):
        return (a[0] - origin[0]) * (b[1] - origin[1]) - (a[1] - origin[1]) * (b[0] - origin[0])

    lower = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 1e-12:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 1e-12:
            upper.pop()
        upper.append(point)
    hull = tuple(lower[:-1] + upper[:-1])
    if len(hull) < 3:
        raise ValueError('convex hull is degenerate')
    return hull


def polygon_signed_area(points):
    points = tuple(_point2(point) for point in points)
    return 0.5 * sum(
        points[index][0] * points[(index + 1) % len(points)][1]
        - points[(index + 1) % len(points)][0] * points[index][1]
        for index in range(len(points))
    )


def _rotate(point, angle):
    cosine, sine = math.cos(angle), math.sin(angle)
    return (cosine * point[0] - sine * point[1], sine * point[0] + cosine * point[1])


def _stable_clockwise(corners):
    corners = list(_point2(point) for point in corners)
    if polygon_signed_area(corners) < 0.0:
        corners.reverse()
    start = min(range(len(corners)), key=lambda index: (corners[index][1], corners[index][0]))
    return tuple(corners[start:] + corners[:start])


def minimum_area_rectangle(hull):
    hull = convex_hull(hull)
    best = None
    for index, first in enumerate(hull):
        second = hull[(index + 1) % len(hull)]
        edge_angle = math.atan2(second[1] - first[1], second[0] - first[0])
        rotated = [_rotate(point, -edge_angle) for point in hull]
        min_x, max_x = min(point[0] for point in rotated), max(point[0] for point in rotated)
        min_y, max_y = min(point[1] for point in rotated), max(point[1] for point in rotated)
        area = (max_x - min_x) * (max_y - min_y)
        if area <= 1e-12:
            continue
        candidate = (area, edge_angle, min_x, max_x, min_y, max_y)
        if best is None or candidate[0] < best[0] - 1e-9:
            best = candidate
    if best is None:
        raise ValueError('minimum-area rectangle is degenerate')
    area, angle, min_x, max_x, min_y, max_y = best
    corners = [_rotate(point, angle) for point in ((min_x, min_y), (max_x, min_y), (max_x, max_y), (min_x, max_y))]
    return _stable_clockwise(corners), area


def _axis_angle(angle):
    return (float(angle) + math.pi / 2.0) % math.pi - math.pi / 2.0


def project_model_geometry(geometry, scene_pose, world_to_camera, camera):
    world_corners = []
    for point in geometry.local_corners_8:
        rotated = rotate_point(point, scene_pose.quaternion_world)
        world_corners.append(tuple(rotated[index] + scene_pose.position_world[index] for index in range(3)))
    corners_camera = transform_points(world_corners, world_to_camera)
    if any(point[2] <= 1e-9 for point in corners_camera):
        raise ValueError('model corner is behind the camera')
    corners_pixel = tuple(
        (camera.fx * point[0] / point[2] + camera.cx, camera.fy * point[1] / point[2] + camera.cy)
        for point in corners_camera
    )
    hull = convex_hull(corners_pixel)
    corners, area = minimum_area_rectangle(hull)
    lengths = [math.dist(corners[index], corners[(index + 1) % 4]) for index in range(4)]
    long_index = max(range(4), key=lambda index: lengths[index])
    long_side = lengths[long_index]
    short_side = lengths[(long_index + 1) % 4]
    first, second = corners[long_index], corners[(long_index + 1) % 4]
    angle = _axis_angle(math.atan2(second[1] - first[1], second[0] - first[0]))
    center = (sum(point[0] for point in corners) / 4.0, sum(point[1] for point in corners) / 4.0)
    normalized = tuple((point[0] / camera.width, point[1] / camera.height) for point in corners)
    inside = all(0.0 <= point[0] <= camera.width and 0.0 <= point[1] <= camera.height for point in corners)
    rotated_center = rotate_point(geometry.local_bbox_center_m, scene_pose.quaternion_world)
    center_world = tuple(rotated_center[index] + scene_pose.position_world[index] for index in range(3))
    center_camera = transform_points((center_world,), world_to_camera)[0]
    distance = math.sqrt(sum(value * value for value in center_camera))
    return ProjectionResult(
        corners_camera, corners_pixel, hull, corners, normalized, center,
        max(long_side, short_side), min(long_side, short_side), angle,
        inside, area, distance,
    )
