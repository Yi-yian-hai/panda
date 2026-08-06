"""Read the authoritative MCB collision box from an SDF model."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .types import ModelGeometry


def _numbers(text, expected, field):
    try:
        values = tuple(float(value) for value in (text or '').split())
    except ValueError as exc:
        raise ValueError('invalid numeric {0}'.format(field)) from exc
    if len(values) != expected or not all(math.isfinite(value) for value in values):
        raise ValueError('{0} must contain {1} finite values'.format(field, expected))
    return values


def load_box_geometry(sdf_path, collision_name='main_collision'):
    """Load one axis-aligned collision box without guessing the model origin."""

    path = Path(sdf_path)
    if not path.is_file():
        raise ValueError('SDF does not exist: {0}'.format(path))
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        raise ValueError('invalid SDF XML: {0}'.format(path)) from exc
    collision = next(
        (element for element in root.findall('.//collision') if element.get('name') == collision_name),
        None,
    )
    if collision is None:
        raise ValueError('collision not found: {0}'.format(collision_name))
    box_size = collision.find('./geometry/box/size')
    if box_size is None:
        raise ValueError('collision is not a box: {0}'.format(collision_name))
    size = _numbers(box_size.text, 3, 'box size')
    pose_element = collision.find('./pose')
    pose = _numbers(pose_element.text if pose_element is not None else '0 0 0 0 0 0', 6, 'collision pose')
    if any(abs(value) > 1e-12 for value in pose[3:]):
        raise ValueError('rotated collision boxes are not supported by this model parser')
    return ModelGeometry.from_box(pose[:3], size)
