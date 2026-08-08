"""Ultralytics检测后端，将模型细节隔离在ROS节点之外。"""

from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

from .mcb_geometry import geometry_from_corners


Point2D = Tuple[float, float]
BBox = Tuple[float, float, float, float]
Corners = Tuple[Point2D, Point2D, Point2D, Point2D]


@dataclass(frozen=True)
class DetectionCandidate:
    """与Ultralytics张量表示无关的单个二维检测结果。"""

    class_name: str
    confidence: float
    center_u: float
    center_v: float
    long_side: float
    short_side: float
    angle_rad: float
    orientation_valid: bool
    bbox_xyxy: Optional[BBox]
    corners: Optional[Corners]


def select_best_detection(
    detections: Iterable[DetectionCandidate],
    target_class_name: str,
    confidence_threshold: float,
) -> Optional[DetectionCandidate]:
    """按类别、阈值和最高置信度选择当前帧目标。"""

    best = None
    for detection in detections:
        if detection.class_name != target_class_name:
            continue
        if detection.confidence < confidence_threshold:
            continue
        if best is None or detection.confidence > best.confidence:
            best = detection
    return best


class UltralyticsDetectionBackend:
    """自动适配Ultralytics Detect、Segment和OBB模型。"""

    SUPPORTED_TASKS = frozenset(('detect', 'segment', 'obb'))

    def __init__(self, model_path: str, device: str):
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                '缺少Python依赖 ultralytics；请在ROS运行环境中安装后重试'
            ) from exc

        self._model = YOLO(model_path)
        self.task = str(self._model.task).lower()
        if self.task not in self.SUPPORTED_TASKS:
            raise RuntimeError(
                '不支持的Ultralytics模型任务类型: {0}'.format(self.task)
            )
        self.names = self._normalize_names(self._model.names)
        self.device = device

    def detect(
        self,
        image,
        confidence_threshold: float,
    ) -> List[DetectionCandidate]:
        """执行一帧推理并返回统一二维候选列表。"""

        results = self._model.predict(
            source=image,
            conf=float(confidence_threshold),
            device=self.device,
            verbose=False,
        )
        if not results:
            return []
        if self.task == 'obb':
            return self._convert_obb(results[0])
        return self._convert_axis_aligned(results[0])

    def _convert_axis_aligned(self, result) -> List[DetectionCandidate]:
        boxes = getattr(result, 'boxes', None)
        if boxes is None:
            return []

        xyxy_rows = self._to_list(boxes.xyxy)
        confidences = self._to_list(boxes.conf)
        class_ids = self._to_list(boxes.cls)
        detections = []
        for xyxy, confidence, class_id in zip(
            xyxy_rows,
            confidences,
            class_ids,
        ):
            x1, y1, x2, y2 = (float(value) for value in xyxy)
            width = max(0.0, x2 - x1)
            height = max(0.0, y2 - y1)
            detections.append(DetectionCandidate(
                class_name=self._class_name(class_id),
                confidence=float(confidence),
                center_u=(x1 + x2) / 2.0,
                center_v=(y1 + y2) / 2.0,
                long_side=max(width, height),
                short_side=min(width, height),
                angle_rad=0.0,
                orientation_valid=False,
                bbox_xyxy=(x1, y1, x2, y2),
                corners=None,
            ))
        return detections

    def _convert_obb(self, result) -> List[DetectionCandidate]:
        obb = getattr(result, 'obb', None)
        if obb is None:
            return []

        corner_rows = self._to_list(obb.xyxyxyxy)
        confidences = self._to_list(obb.conf)
        class_ids = self._to_list(obb.cls)
        detections = []
        for raw_corners, confidence, class_id in zip(
            corner_rows,
            confidences,
            class_ids,
        ):
            corners = tuple(
                (float(point[0]), float(point[1]))
                for point in raw_corners
            )
            try:
                geometry = geometry_from_corners(corners)
            except ValueError:
                continue
            x_values = tuple(point[0] for point in corners)
            y_values = tuple(point[1] for point in corners)
            detections.append(DetectionCandidate(
                class_name=self._class_name(class_id),
                confidence=float(confidence),
                center_u=geometry.center_u,
                center_v=geometry.center_v,
                long_side=geometry.long_side,
                short_side=geometry.short_side,
                angle_rad=geometry.angle_rad,
                orientation_valid=True,
                bbox_xyxy=(
                    min(x_values),
                    min(y_values),
                    max(x_values),
                    max(y_values),
                ),
                corners=corners,
            ))
        return detections

    def _class_name(self, class_id) -> str:
        index = int(class_id)
        return self.names.get(index, str(index))

    @staticmethod
    def _normalize_names(names) -> dict:
        if isinstance(names, dict):
            return {int(key): str(value) for key, value in names.items()}
        if isinstance(names, Sequence):
            return {index: str(value) for index, value in enumerate(names)}
        raise RuntimeError('Ultralytics模型未提供有效的类别名称映射')

    @staticmethod
    def _to_list(value):
        if hasattr(value, 'cpu'):
            value = value.cpu()
        if hasattr(value, 'numpy'):
            value = value.numpy()
        if hasattr(value, 'tolist'):
            value = value.tolist()
        return value
