"""MCB视觉识别第一版ROS 2节点。

本节点只发布二维视觉结果，不读取深度、不发布TF、不控制机器人。

``target_2d.data`` 固定字段：
  0 center_u_px, 1 center_v_px, 2 long_side_px, 3 short_side_px,
  4 angle_rad, 5 confidence, 6 orientation_valid (OBB为1.0，否则0.0)。
"""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
import cv2
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32MultiArray

try:
    from vision_msgs.msg import Detection2D, Detection2DArray
    from vision_msgs.msg import ObjectHypothesisWithPose
    VISION_MSGS_AVAILABLE = True
except ImportError:
    Detection2D = Detection2DArray = ObjectHypothesisWithPose = None
    VISION_MSGS_AVAILABLE = False

from .mcb_detection_backend import (
    DetectionCandidate,
    UltralyticsDetectionBackend,
    select_best_detection,
)
from .mcb_geometry import (
    MeasurementStabilizer,
    NormalizedRegion,
    TargetMeasurement,
    detection_allowed_by_regions,
    target_measurement_data,
)


class McbVisionNode(Node):
    """订阅RGB图像并发布当前最佳MCB的二维测量。"""

    def __init__(self):
        super().__init__('mcb_vision_node')
        self._declare_parameters()

        model_path = self._resolve_model_path(
            str(self.get_parameter('model_path').value)
        )
        image_topic = str(self.get_parameter('image_topic').value).strip()
        self._target_class_name = str(
            self.get_parameter('target_class_name').value
        ).strip()
        self._confidence_threshold = float(
            self.get_parameter('confidence_threshold').value
        )
        device = str(self.get_parameter('device').value).strip()
        stability_window = int(self.get_parameter('stability_window').value)
        self._publish_annotated = bool(
            self.get_parameter('publish_annotated_image').value
        )
        self._pickup_roi = NormalizedRegion(
            bool(self.get_parameter('pickup_roi.enabled').value),
            float(self.get_parameter('pickup_roi.x_min').value),
            float(self.get_parameter('pickup_roi.y_min').value),
            float(self.get_parameter('pickup_roi.x_max').value),
            float(self.get_parameter('pickup_roi.y_max').value),
        )
        self._exclusion_regions = self._parse_exclusion_regions(
            self.get_parameter('static_exclusion_regions').value
        )
        self._validate_parameters(
            model_path=model_path,
            image_topic=image_topic,
            target_class_name=self._target_class_name,
            confidence_threshold=self._confidence_threshold,
            device=device,
            stability_window=stability_window,
        )

        self._bridge = CvBridge()
        self._backend = UltralyticsDetectionBackend(str(model_path), device)
        self._stabilizer = MeasurementStabilizer(stability_window)
        self._valid_publisher = self.create_publisher(
            Bool,
            str(self.get_parameter('valid_topic').value),
            10,
        )
        self._target_publisher = self.create_publisher(
            Float32MultiArray,
            str(self.get_parameter('target_topic').value),
            10,
        )
        self._orientation_publisher = self.create_publisher(
            Bool,
            str(self.get_parameter('orientation_valid_topic').value),
            10,
        )
        self._detection_publisher = None
        if VISION_MSGS_AVAILABLE:
            self._detection_publisher = self.create_publisher(
                Detection2DArray,
                str(self.get_parameter('detection_topic').value),
                10,
            )
        self._annotated_publisher = None
        if self._publish_annotated:
            self._annotated_publisher = self.create_publisher(
                Image,
                str(self.get_parameter('annotated_image_topic').value),
                10,
            )
        self._image_subscription = self.create_subscription(
            Image,
            image_topic,
            self._image_callback,
            qos_profile_sensor_data,
        )

        available_classes = ', '.join(self._backend.names.values())
        self.get_logger().info(
            'MCB视觉节点已启动: task={0}, target={1}, classes=[{2}], model={3}'.format(
                self._backend.task,
                self._target_class_name,
                available_classes,
                model_path,
            )
        )
        if self._target_class_name not in self._backend.names.values():
            self.get_logger().warning(
                '目标类别“{0}”不在模型类别中: [{1}]'.format(
                    self._target_class_name,
                    available_classes,
                )
            )
        if self._backend.task != 'obb':
            self.get_logger().warning(
                '当前模型不是OBB；angle_rad固定为0，orientation_valid固定为false'
            )
        if not VISION_MSGS_AVAILABLE:
            self.get_logger().warning(
                'vision_msgs不可用；不发布detection_2d，target_2d没有header，'
                '下游只能使用带年龄限制的非严格同步兼容模式'
            )

        # 后续版本接入点（本版不声明、不订阅、不发布）：
        # depth_topic, camera_info_topic, camera_frame, world_frame
        # /vision/mcb/target_pose (geometry_msgs/msg/PoseStamped)
        # pregrasp_pose, grasp_pose, lift_pose
        # gripper_yaw = object_yaw + camera_to_world_yaw + gripper_axis_offset

    def _declare_parameters(self) -> None:
        self.declare_parameter('model_path', '')
        self.declare_parameter('image_topic', '')
        self.declare_parameter('target_class_name', 'cube')
        self.declare_parameter('confidence_threshold', 0.50)
        self.declare_parameter('device', 'cpu')
        self.declare_parameter(
            'annotated_image_topic',
            '/vision/mcb/annotated_image',
        )
        self.declare_parameter('target_topic', '/vision/mcb/target_2d')
        self.declare_parameter('valid_topic', '/vision/mcb/valid')
        self.declare_parameter(
            'orientation_valid_topic',
            '/vision/mcb/orientation_valid',
        )
        self.declare_parameter('detection_topic', '/vision/mcb/detection_2d')
        self.declare_parameter('stability_window', 1)
        self.declare_parameter('publish_annotated_image', True)
        self.declare_parameter('pickup_roi.enabled', True)
        self.declare_parameter('pickup_roi.x_min', 0.0)
        self.declare_parameter('pickup_roi.y_min', 0.0)
        self.declare_parameter('pickup_roi.x_max', 1.0)
        self.declare_parameter('pickup_roi.y_max', 1.0)
        # Reserved for the later DIN-rail stage; V2 perception does not use it.
        self.declare_parameter('assembly_roi.enabled', False)
        self.declare_parameter('assembly_roi.x_min', 0.0)
        self.declare_parameter('assembly_roi.y_min', 0.0)
        self.declare_parameter('assembly_roi.x_max', 1.0)
        self.declare_parameter('assembly_roi.y_max', 1.0)
        # Flattened normalized rectangles: [x_min,y_min,x_max,y_max, ...].
        self.declare_parameter(
            'static_exclusion_regions',
            [],
            ParameterDescriptor(dynamic_typing=True),
        )

    @staticmethod
    def _parse_exclusion_regions(flat_values):
        values = [float(value) for value in (flat_values or [])]
        if len(values) % 4:
            raise RuntimeError(
                'static_exclusion_regions必须按每4个归一化边界值配置'
            )
        return tuple(
            NormalizedRegion(True, *values[index:index + 4])
            for index in range(0, len(values), 4)
        )

    @staticmethod
    def _resolve_model_path(configured_path: str) -> Path:
        if configured_path.strip():
            return Path(configured_path).expanduser()
        return (
            Path(get_package_share_directory('vision'))
            / 'models'
            / 'best.pt'
        )

    def _validate_parameters(
        self,
        model_path: Path,
        image_topic: str,
        target_class_name: str,
        confidence_threshold: float,
        device: str,
        stability_window: int,
    ) -> None:
        if not model_path.is_file():
            raise RuntimeError('model_path文件不存在: {0}'.format(model_path))
        if not image_topic:
            raise RuntimeError(
                'image_topic不能为空；请通过launch参数指定已确认的RGB图像话题'
            )
        if not target_class_name:
            raise RuntimeError('target_class_name不能为空')
        if not 0.0 <= confidence_threshold <= 1.0:
            raise RuntimeError('confidence_threshold必须位于[0.0, 1.0]')
        if not device:
            raise RuntimeError('device不能为空')
        if stability_window < 1:
            raise RuntimeError('stability_window必须大于等于1')
        for parameter_name in (
            'annotated_image_topic',
            'target_topic',
            'valid_topic',
            'orientation_valid_topic',
            'detection_topic',
        ):
            if not str(self.get_parameter(parameter_name).value).strip():
                raise RuntimeError('{0}不能为空'.format(parameter_name))

    def _image_callback(self, message: Image) -> None:
        try:
            image = self._bridge.imgmsg_to_cv2(
                message,
                desired_encoding='bgr8',
            )
        except Exception as exc:
            self._invalidate_current_frame(
                'RGB图像转换失败: {0}'.format(exc), message.header
            )
            return

        try:
            detections = self._backend.detect(
                image,
                self._confidence_threshold,
            )
            selected = select_best_detection(
                detections,
                self._target_class_name,
                self._confidence_threshold,
            )
        except Exception as exc:
            self._invalidate_current_frame(
                '模型推理失败: {0}'.format(exc), message.header
            )
            self._publish_annotation(message, image, None, None, 'INFERENCE ERROR')
            return

        if selected is None:
            self._invalidate_current_frame(None, message.header)
            self._publish_annotation(message, image, None, None, 'MCB NOT DETECTED')
            return

        allowed, region_reason = detection_allowed_by_regions(
            selected.center_u,
            selected.center_v,
            image.shape[1],
            image.shape[0],
            self._pickup_roi,
            self._exclusion_regions,
        )
        if not allowed:
            self._invalidate_current_frame(None, message.header)
            self._publish_annotation(
                message, image, selected, None, region_reason
            )
            return

        stable = self._stabilizer.add(TargetMeasurement(
            center_u=selected.center_u,
            center_v=selected.center_v,
            long_side=selected.long_side,
            short_side=selected.short_side,
            angle_rad=selected.angle_rad,
            confidence=selected.confidence,
            orientation_valid=selected.orientation_valid,
        ))
        target_message = Float32MultiArray()
        # 固定协议：u, v, 长边, 短边, 角度(rad), 置信度, 方向有效标志。
        target_message.data = target_measurement_data(stable)
        self._target_publisher.publish(target_message)
        self._valid_publisher.publish(Bool(data=True))
        self._orientation_publisher.publish(
            Bool(data=stable.orientation_valid)
        )
        self._publish_detection(message.header, selected)
        self._publish_annotation(message, image, selected, stable, None)

    def _invalidate_current_frame(self, error_message, header=None) -> None:
        self._stabilizer.clear()
        self._valid_publisher.publish(Bool(data=False))
        self._orientation_publisher.publish(Bool(data=False))
        self._publish_detection(header, None)
        if error_message:
            self.get_logger().error(error_message)

    def _publish_detection(self, header, selected) -> None:
        if self._detection_publisher is None or header is None:
            return
        array_message = Detection2DArray()
        array_message.header = header
        if selected is not None:
            detection = Detection2D()
            detection.header = header
            detection.bbox.center.position.x = float(selected.center_u)
            detection.bbox.center.position.y = float(selected.center_v)
            detection.bbox.center.theta = (
                float(selected.angle_rad)
                if selected.orientation_valid else 0.0
            )
            detection.bbox.size_x = float(selected.long_side)
            detection.bbox.size_y = float(selected.short_side)
            # Stamped strict consumers use this standard string field instead
            # of racing the separate unstamped Bool callback.
            detection.id = (
                'orientation_valid' if selected.orientation_valid
                else 'orientation_invalid'
            )
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = selected.class_name
            hypothesis.hypothesis.score = float(selected.confidence)
            detection.results.append(hypothesis)
            array_message.detections.append(detection)
        self._detection_publisher.publish(array_message)

    def _publish_annotation(
        self,
        source_message: Image,
        image,
        selected: DetectionCandidate,
        stable: TargetMeasurement,
        status_text,
    ) -> None:
        if self._annotated_publisher is None:
            return
        annotated = image.copy()
        self._draw_regions(annotated)
        if selected is not None and stable is not None:
            self._draw_detection(annotated, selected, stable)
        elif selected is not None:
            center = (
                int(round(selected.center_u)),
                int(round(selected.center_v)),
            )
            cv2.drawMarker(
                annotated, center, (0, 0, 255), cv2.MARKER_TILTED_CROSS, 24, 3
            )
            cv2.putText(
                annotated, status_text or 'ROI REJECTED',
                (max(5, center[0] - 100), max(25, center[1] - 20)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2, cv2.LINE_AA,
            )
        elif status_text:
            cv2.putText(
                annotated,
                status_text,
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
        annotated_message = self._bridge.cv2_to_imgmsg(
            annotated,
            encoding='bgr8',
        )
        annotated_message.header = source_message.header
        self._annotated_publisher.publish(annotated_message)

    def _draw_regions(self, image) -> None:
        height, width = image.shape[:2]
        regions = ((self._pickup_roi, (255, 255, 0), 'pickup_roi'),) + tuple(
            (region, (255, 0, 255), 'exclusion')
            for region in self._exclusion_regions
        )
        for region, color, label in regions:
            if not region.enabled:
                continue
            start = (int(region.x_min * width), int(region.y_min * height))
            end = (int(region.x_max * width), int(region.y_max * height))
            cv2.rectangle(image, start, end, color, 2)
            cv2.putText(
                image, label, (start[0] + 4, max(18, start[1] + 18)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA,
            )

    @staticmethod
    def _draw_detection(image, detection, measurement) -> None:
        green = (0, 255, 0)
        red = (0, 0, 255)
        cyan = (255, 255, 0)
        yellow = (0, 255, 255)
        if detection.corners:
            points = tuple(
                (int(round(point[0])), int(round(point[1])))
                for point in detection.corners
            )
            for index, point in enumerate(points):
                cv2.line(image, point, points[(index + 1) % 4], green, 2)
        elif detection.bbox_xyxy:
            x1, y1, x2, y2 = detection.bbox_xyxy
            cv2.rectangle(
                image,
                (int(round(x1)), int(round(y1))),
                (int(round(x2)), int(round(y2))),
                green,
                2,
            )

        center = (
            int(round(measurement.center_u)),
            int(round(measurement.center_v)),
        )
        cv2.circle(image, center, 4, red, -1)

        draw_angle = measurement.angle_rad
        if not measurement.orientation_valid and detection.bbox_xyxy:
            x1, y1, x2, y2 = detection.bbox_xyxy
            draw_angle = 0.0 if (x2 - x1) >= (y2 - y1) else math.pi / 2.0
        long_delta = (
            math.cos(draw_angle) * measurement.long_side / 2.0,
            math.sin(draw_angle) * measurement.long_side / 2.0,
        )
        short_delta = (
            -math.sin(draw_angle) * measurement.short_side / 2.0,
            math.cos(draw_angle) * measurement.short_side / 2.0,
        )
        McbVisionNode._draw_axis(image, center, long_delta, cyan)
        McbVisionNode._draw_axis(image, center, short_delta, yellow)

        orientation_text = (
            'orientation_valid=true'
            if measurement.orientation_valid
            else 'orientation_valid=false NO ORIENTATION'
        )
        lines = (
            '{0} conf={1:.3f}'.format(
                detection.class_name,
                measurement.confidence,
            ),
            'center=({0:.1f}, {1:.1f}) long={2:.1f} short={3:.1f}'.format(
                measurement.center_u,
                measurement.center_v,
                measurement.long_side,
                measurement.short_side,
            ),
            'angle={0:.4f} rad {1}'.format(
                measurement.angle_rad,
                orientation_text,
            ),
        )
        top = max(25, center[1] - 45)
        left = max(5, center[0] - 100)
        for index, text in enumerate(lines):
            cv2.putText(
                image,
                text,
                (left, top + index * 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

    @staticmethod
    def _draw_axis(image, center, delta, color) -> None:
        start = (
            int(round(center[0] - delta[0])),
            int(round(center[1] - delta[1])),
        )
        end = (
            int(round(center[0] + delta[0])),
            int(round(center[1] + delta[1])),
        )
        cv2.line(image, start, end, color, 2)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = McbVisionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
