"""Read-only ROS evaluator for Gazebo truth and task-level MCB observations."""

import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
from geometry_msgs.msg import PoseStamped, Vector3Stamped

from assembly_task_interfaces.msg import ObjectObservation

from .truth_evaluator import append_evaluation_csv, evaluate_truth_sample


def _stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _yaw(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class McbSyntheticTruthEvaluatorNode(Node):
    """Append metrics only when a coherent truth snapshot is available."""

    def __init__(self):
        super().__init__('mcb_synthetic_truth_evaluator')
        self._declare_parameters()
        self._output = Path(str(self.get_parameter('output_csv').value)).expanduser()
        self._maximum_delta = float(self.get_parameter('maximum_stamp_delta_sec').value)
        if self._maximum_delta <= 0.0:
            raise RuntimeError('maximum_stamp_delta_sec must be positive')
        self._truth = {}
        self._sample_id = ''
        self._truth_metadata = {}
        self._grasp_feasible = False
        self._grasp_reason = ''
        self._recommended_type = ''
        self._written_observations = set()
        self._create_subscriptions()
        self.get_logger().info(
            'Truth evaluator started in read-only mode: {0}'.format(self._output)
        )

    def _declare_parameters(self):
        defaults = {
            'output_csv': 'datasets/mcb_obb_synth_v1/evaluation/v2_vs_truth.csv',
            'maximum_stamp_delta_sec': 0.5,
            'sample_id_topic': '/dataset/mcb/sample_id',
            'truth_pose_topic': '/dataset/mcb/truth_pose',
            'truth_size_topic': '/dataset/mcb/truth_size',
            'truth_axes_topic': '/dataset/mcb/truth_axes',
            'truth_distance_topic': '/dataset/mcb/truth_distance',
            'truth_yaw_topic': '/dataset/mcb/truth_yaw',
            'truth_metadata_topic': '/dataset/mcb/truth_metadata',
            'observation_topic': '/task_perception/object_observations',
            'grasp_feasible_topic': '/vision/mcb/grasp_feasible',
            'grasp_reason_topic': '/vision/mcb/grasp_reason',
            'recommended_type_topic': '/vision/mcb/recommended_grasp_type',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _topic(self, name):
        value = str(self.get_parameter(name).value)
        if not value:
            raise RuntimeError(name + ' must not be empty')
        return value

    def _create_subscriptions(self):
        subscribe = self.create_subscription
        subscribe(String, self._topic('sample_id_topic'), lambda msg: setattr(self, '_sample_id', str(msg.data)), 10)
        subscribe(PoseStamped, self._topic('truth_pose_topic'), lambda msg: self._truth.__setitem__('pose', msg), 10)
        subscribe(Vector3Stamped, self._topic('truth_size_topic'), lambda msg: self._truth.__setitem__('size', msg), 10)
        subscribe(Float32MultiArray, self._topic('truth_axes_topic'), lambda msg: self._truth.__setitem__('axes', tuple(msg.data)), 10)
        subscribe(Float32, self._topic('truth_distance_topic'), lambda msg: self._truth.__setitem__('distance', float(msg.data)), 10)
        subscribe(Float32, self._topic('truth_yaw_topic'), lambda msg: self._truth.__setitem__('yaw', float(msg.data)), 10)
        subscribe(String, self._topic('truth_metadata_topic'), self._on_metadata, 10)
        subscribe(ObjectObservation, self._topic('observation_topic'), self._on_observation, 10)
        subscribe(Bool, self._topic('grasp_feasible_topic'), lambda msg: setattr(self, '_grasp_feasible', bool(msg.data)), 10)
        subscribe(String, self._topic('grasp_reason_topic'), lambda msg: setattr(self, '_grasp_reason', str(msg.data)), 10)
        subscribe(String, self._topic('recommended_type_topic'), lambda msg: setattr(self, '_recommended_type', str(msg.data)), 10)

    def _on_metadata(self, message):
        value = str(message.data).strip()
        if not value:
            self._truth_metadata = {}
            return
        try:
            path = Path(value).expanduser()
            if path.is_file():
                self._truth_metadata = json.loads(path.read_text(encoding='utf-8'))
            else:
                self._truth_metadata = json.loads(value)
        except (OSError, ValueError) as exc:
            self.get_logger().warning('truth metadata unavailable: {0}'.format(exc))
            self._truth_metadata = {}

    def _truth_ready(self):
        axes = self._truth.get('axes', ())
        return (
            bool(self._sample_id)
            and all(key in self._truth for key in ('pose', 'size', 'distance', 'yaw'))
            and len(axes) == 9
        )

    def _on_observation(self, message):
        if message.observation_id in self._written_observations or not self._truth_ready():
            return
        truth_pose = self._truth['pose']
        if truth_pose.header.frame_id != message.header.frame_id:
            self.get_logger().warning('truth/estimate frame mismatch; row not written')
            return
        if abs(_stamp_seconds(truth_pose.header.stamp) - _stamp_seconds(message.header.stamp)) > self._maximum_delta:
            self.get_logger().warning('truth/estimate stamp mismatch; row not written')
            return
        size = self._truth['size'].vector
        axes = self._truth['axes']
        grasp_truth = self._truth_metadata.get('ground_truth_graspability', {})
        truth = {
            'sample_id': self._sample_id,
            'stamp': _stamp_seconds(truth_pose.header.stamp),
            'frame_id': truth_pose.header.frame_id,
            'center_world_m': (
                truth_pose.pose.position.x, truth_pose.pose.position.y,
                truth_pose.pose.position.z,
            ),
            'distance_camera_m': self._truth['distance'],
            'length_m': size.x, 'width_m': size.y, 'height_m': size.z,
            'yaw_world_rad': self._truth['yaw'],
            'surface_normal_world': tuple(axes[6:9]),
            'short_side_graspable': bool(grasp_truth.get('short_side_geometrically_graspable', False)),
            'long_side_graspable': bool(grasp_truth.get('long_side_geometrically_graspable', False)),
        }
        estimate = {
            'detected': message.detected,
            'orientation_valid': message.orientation_valid,
            'measurement_valid': message.measurement_valid,
            'grasp_feasible': self._grasp_feasible,
            'grasp_reason': self._grasp_reason or ';'.join(message.status_reasons),
            'recommended_grasp_type': self._recommended_type,
        }
        if message.measurement_valid:
            estimate.update({
                'center_world_m': (
                    message.pose.position.x, message.pose.position.y,
                    message.pose.position.z,
                ),
                'distance_camera_m': message.distance_m,
                'length_m': message.size.x,
                'width_m': message.size.y,
                'height_m': message.size.z,
                'yaw_world_rad': _yaw(message.pose.orientation),
                'surface_normal_world': (
                    message.surface_normal.x, message.surface_normal.y,
                    message.surface_normal.z,
                ),
            })
        row = evaluate_truth_sample(truth, estimate)
        append_evaluation_csv(self._output, row)
        self._written_observations.add(message.observation_id)
        self.get_logger().info('appended truth evaluation for ' + self._sample_id)


def main(args=None):
    rclpy.init(args=args)
    node = McbSyntheticTruthEvaluatorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
