"""YOLO-OBB label contracts and 180-degree-equivalent metrics."""

import math

from .projection import polygon_signed_area


def _orientation(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _proper_intersection(a, b, c, d):
    return _orientation(a, b, c) * _orientation(a, b, d) < 0.0 and _orientation(c, d, a) * _orientation(c, d, b) < 0.0


def validate_obb_corners(corners, normalized=False, minimum_area=1e-12):
    points = tuple(tuple(float(value) for value in point) for point in corners)
    if len(points) != 4 or any(len(point) != 2 for point in points):
        raise ValueError('OBB must contain four xy corners')
    if not all(math.isfinite(value) for point in points for value in point):
        raise ValueError('OBB corners must be finite')
    if normalized and not all(0.0 <= value <= 1.0 for point in points for value in point):
        raise ValueError('normalized OBB corners must be in [0, 1]')
    if len(set(points)) != 4 or abs(polygon_signed_area(points)) <= float(minimum_area):
        raise ValueError('OBB is degenerate')
    if _proper_intersection(points[0], points[1], points[2], points[3]) or _proper_intersection(points[1], points[2], points[3], points[0]):
        raise ValueError('OBB corners self-intersect')
    return points


def serialize_yolo_obb(class_id, normalized_corners):
    if isinstance(class_id, bool) or int(class_id) != class_id or int(class_id) < 0:
        raise ValueError('class_id must be a nonnegative integer')
    corners = validate_obb_corners(normalized_corners, normalized=True)
    values = [str(int(class_id))] + ['{0:.8f}'.format(value) for point in corners for value in point]
    return ' '.join(values)


def parse_yolo_obb_line(line):
    fields = str(line).split()
    if len(fields) != 9:
        raise ValueError('YOLO-OBB label must contain exactly nine fields')
    try:
        class_value = float(fields[0])
        values = [float(value) for value in fields[1:]]
    except ValueError as exc:
        raise ValueError('YOLO-OBB label contains a nonnumeric field') from exc
    if not class_value.is_integer() or class_value < 0.0:
        raise ValueError('class_id must be a nonnegative integer')
    corners = tuple((values[index], values[index + 1]) for index in range(0, 8, 2))
    return int(class_value), validate_obb_corners(corners, normalized=True)


def normalize_axis_angle(angle_rad):
    if not math.isfinite(float(angle_rad)):
        raise ValueError('angle must be finite')
    return (float(angle_rad) + math.pi / 2.0) % math.pi - math.pi / 2.0


def standardize_long_short(side_a, side_b, angle_a_rad):
    side_a, side_b = float(side_a), float(side_b)
    if not all(math.isfinite(value) and value > 0.0 for value in (side_a, side_b)):
        raise ValueError('side lengths must be finite and positive')
    if side_a >= side_b:
        return side_a, side_b, normalize_axis_angle(angle_a_rad)
    return side_b, side_a, normalize_axis_angle(float(angle_a_rad) + math.pi / 2.0)


def angle_error_pi_equivalent(predicted, truth):
    delta = abs(normalize_axis_angle(float(predicted) - float(truth)))
    return min(delta, math.pi - delta)
