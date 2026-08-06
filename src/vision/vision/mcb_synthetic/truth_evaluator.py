"""Dependency-light Gazebo truth versus V2 perception metrics."""

import csv
import math
from pathlib import Path


ERROR_FIELDS = (
    'center_error_m',
    'distance_error_m',
    'length_error_m',
    'width_error_m',
    'height_error_m',
    'yaw_error_rad',
    'normal_error_rad',
)

CSV_FIELDS = (
    'sample_id', 'stamp', 'frame_id', 'detected', 'orientation_valid',
    'measurement_valid', 'grasp_feasible', 'grasp_reason',
    'center_error_m', 'distance_error_m', 'length_error_m',
    'width_error_m', 'height_error_m', 'yaw_error_rad',
    'normal_error_rad', 'obb_angle_error_rad',
    'estimated_length_m', 'estimated_width_m', 'estimated_height_m',
    'truth_length_m', 'truth_width_m', 'truth_height_m',
    'recommended_grasp_type', 'truth_short_side_graspable',
    'truth_long_side_graspable',
)


def _finite_vector(values, name):
    result = tuple(float(value) for value in values)
    if len(result) != 3 or not all(math.isfinite(value) for value in result):
        raise ValueError('{0} must contain three finite values'.format(name))
    return result


def _unit(values, name):
    values = _finite_vector(values, name)
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-12:
        raise ValueError('{0} norm must be positive'.format(name))
    return tuple(value / norm for value in values)


def yaw_axis_error(first, second):
    """Absolute yaw error for an unoriented axis, modulo pi."""

    first, second = float(first), float(second)
    if not math.isfinite(first) or not math.isfinite(second):
        raise ValueError('yaw values must be finite')
    difference = abs((first - second) % math.pi)
    return min(difference, math.pi - difference)


def normal_angle_error(first, second):
    """Directed surface-normal angle in radians."""

    first = _unit(first, 'first normal')
    second = _unit(second, 'second normal')
    dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(first, second))))
    return math.acos(dot)


def _finite_scalar(mapping, key):
    value = float(mapping[key])
    if not math.isfinite(value):
        raise ValueError('{0} must be finite'.format(key))
    return value


def evaluate_truth_sample(truth, estimate):
    """Return one CSV-ready evaluation row without inventing missing errors."""

    row = {
        'sample_id': str(truth.get('sample_id', '')),
        'stamp': truth.get('stamp'),
        'frame_id': str(truth.get('frame_id', '')),
        'detected': bool(estimate.get('detected', False)),
        'orientation_valid': bool(estimate.get('orientation_valid', False)),
        'measurement_valid': bool(estimate.get('measurement_valid', False)),
        'grasp_feasible': bool(estimate.get('grasp_feasible', False)),
        'grasp_reason': str(estimate.get('grasp_reason', '')),
        'recommended_grasp_type': str(estimate.get('recommended_grasp_type', '')),
        'truth_length_m': _finite_scalar(truth, 'length_m'),
        'truth_width_m': _finite_scalar(truth, 'width_m'),
        'truth_height_m': _finite_scalar(truth, 'height_m'),
        'truth_short_side_graspable': bool(truth.get('short_side_graspable', False)),
        'truth_long_side_graspable': bool(truth.get('long_side_graspable', False)),
    }
    row.update({key: None for key in ERROR_FIELDS})
    # This evaluator measures 3D world yaw only. The 2D OBB angle metric is
    # produced by mcb_obb_validate and deliberately remains a separate column.
    row['obb_angle_error_rad'] = None
    for key in ('length_m', 'width_m', 'height_m'):
        row['estimated_' + key] = None

    if not row['detected'] or not row['measurement_valid']:
        return row

    truth_center = _finite_vector(truth['center_world_m'], 'truth center')
    estimated_center = _finite_vector(estimate['center_world_m'], 'estimated center')
    row['center_error_m'] = math.dist(truth_center, estimated_center)
    row['distance_error_m'] = abs(
        _finite_scalar(truth, 'distance_camera_m')
        - _finite_scalar(estimate, 'distance_camera_m')
    )
    for dimension in ('length_m', 'width_m', 'height_m'):
        estimated = _finite_scalar(estimate, dimension)
        row['estimated_' + dimension] = estimated
        row[dimension.replace('_m', '_error_m')] = abs(
            estimated - _finite_scalar(truth, dimension)
        )
    row['yaw_error_rad'] = yaw_axis_error(
        _finite_scalar(truth, 'yaw_world_rad'),
        _finite_scalar(estimate, 'yaw_world_rad'),
    )
    row['normal_error_rad'] = normal_angle_error(
        truth['surface_normal_world'], estimate['surface_normal_world']
    )
    return row


def append_evaluation_csv(path, row):
    """Append one row, representing unavailable numeric metrics as empty CSV."""

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    write_header = not path.exists() or path.stat().st_size == 0
    with path.open('a', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS, extrasaction='ignore')
        if write_header:
            writer.writeheader()
        writer.writerow({key: '' if row.get(key) is None else row.get(key) for key in CSV_FIELDS})
