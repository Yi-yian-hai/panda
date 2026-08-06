"""MCB二维检测结果可复用的纯Python几何与稳定处理。"""

from collections import deque
from dataclasses import dataclass
import math
from statistics import median
from typing import Iterable, Sequence, Tuple


Point2D = Tuple[float, float]


@dataclass(frozen=True)
class OrientedGeometry:
    """由旋转框四角点得到的二维几何。"""

    center_u: float
    center_v: float
    long_side: float
    short_side: float
    angle_rad: float


@dataclass(frozen=True)
class TargetMeasurement:
    """发布前的目标二维测量，所有角度单位均为弧度。"""

    center_u: float
    center_v: float
    long_side: float
    short_side: float
    angle_rad: float
    confidence: float
    orientation_valid: bool


@dataclass(frozen=True)
class NormalizedRegion:
    """Configurable normalized image rectangle used only for software filtering."""

    enabled: bool
    x_min: float
    y_min: float
    x_max: float
    y_max: float

    def __post_init__(self):
        if not (
            0.0 <= self.x_min <= self.x_max <= 1.0
            and 0.0 <= self.y_min <= self.y_max <= 1.0
        ):
            raise ValueError('normalized region bounds must be within [0, 1]')

    def contains(self, x_normalized: float, y_normalized: float) -> bool:
        return self.enabled and (
            self.x_min <= x_normalized <= self.x_max
            and self.y_min <= y_normalized <= self.y_max
        )


def target_measurement_data(measurement: TargetMeasurement):
    """Serialize the immutable seven-field legacy protocol in its original order."""

    return [
        float(measurement.center_u),
        float(measurement.center_v),
        float(measurement.long_side),
        float(measurement.short_side),
        float(measurement.angle_rad),
        float(measurement.confidence),
        1.0 if measurement.orientation_valid else 0.0,
    ]


def detection_allowed_by_regions(
    center_u: float,
    center_v: float,
    image_width: int,
    image_height: int,
    pickup_roi: NormalizedRegion,
    exclusion_regions,
):
    """Apply pickup/exclusion policy without modifying any Gazebo entity."""

    if image_width <= 0 or image_height <= 0:
        return False, 'INVALID_IMAGE_SIZE'
    x_normalized = float(center_u) / float(image_width)
    y_normalized = float(center_v) / float(image_height)
    if pickup_roi.enabled and not pickup_roi.contains(x_normalized, y_normalized):
        return False, 'OUTSIDE_PICKUP_ROI'
    if any(region.contains(x_normalized, y_normalized) for region in exclusion_regions):
        return False, 'STATIC_EXCLUSION_REGION'
    return True, 'OK'


def normalize_axis_angle(angle_rad: float) -> float:
    """将180度等价的轴角归一化到[-pi/2, pi/2)。"""

    return (float(angle_rad) + math.pi / 2.0) % math.pi - math.pi / 2.0


def geometry_from_corners(corners: Iterable[Sequence[float]]) -> OrientedGeometry:
    """从依次排列的四角点计算中心、长短边和长轴方向。"""

    points = tuple((float(point[0]), float(point[1])) for point in corners)
    if len(points) != 4:
        raise ValueError('an oriented box must contain exactly four corners')

    center_u = sum(point[0] for point in points) / 4.0
    center_v = sum(point[1] for point in points) / 4.0
    edge_vectors = (
        (points[1][0] - points[0][0], points[1][1] - points[0][1]),
        (points[2][0] - points[1][0], points[2][1] - points[1][1]),
    )
    edge_lengths = tuple(math.hypot(dx, dy) for dx, dy in edge_vectors)
    if min(edge_lengths) <= 0.0:
        raise ValueError('oriented box sides must have non-zero length')

    long_index = 0 if edge_lengths[0] >= edge_lengths[1] else 1
    long_vector = edge_vectors[long_index]
    return OrientedGeometry(
        center_u=center_u,
        center_v=center_v,
        long_side=edge_lengths[long_index],
        short_side=edge_lengths[1 - long_index],
        angle_rad=normalize_axis_angle(math.atan2(long_vector[1], long_vector[0])),
    )


class MeasurementStabilizer:
    """对最近若干个当前有效检测做中位数和180度周期角度稳定。"""

    def __init__(self, window_size: int):
        if int(window_size) < 1:
            raise ValueError('window_size must be at least 1')
        self._samples = deque(maxlen=int(window_size))

    def clear(self) -> None:
        """清除旧检测，防止目标消失后沿用过期坐标。"""

        self._samples.clear()

    def add(self, measurement: TargetMeasurement) -> TargetMeasurement:
        """加入当前有效测量并返回窗口稳定结果。"""

        self._samples.append(measurement)
        samples = tuple(self._samples)
        orientation_valid = all(sample.orientation_valid for sample in samples)
        angle_rad = self._mean_axis_angle(samples) if orientation_valid else 0.0
        return TargetMeasurement(
            center_u=median(sample.center_u for sample in samples),
            center_v=median(sample.center_v for sample in samples),
            long_side=median(sample.long_side for sample in samples),
            short_side=median(sample.short_side for sample in samples),
            angle_rad=angle_rad,
            confidence=median(sample.confidence for sample in samples),
            orientation_valid=orientation_valid,
        )

    @staticmethod
    def _mean_axis_angle(samples) -> float:
        doubled_sine = sum(math.sin(2.0 * sample.angle_rad) for sample in samples)
        doubled_cosine = sum(math.cos(2.0 * sample.angle_rad) for sample in samples)
        return normalize_axis_angle(math.atan2(doubled_sine, doubled_cosine) / 2.0)
