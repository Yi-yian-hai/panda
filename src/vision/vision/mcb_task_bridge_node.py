"""Bridge existing MCB V2 perception into robot-neutral task messages.

This node creates publishers and subscriptions only. It has no planning,
trajectory, gripper, navigation, robot-control, or Gazebo mutation client.
"""

import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Vector3, Vector3Stamped
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from assembly_task_interfaces.msg import (
    GraspCandidate,
    GraspCandidateArray,
    ObjectObservation,
)

from .mcb_task_bridge import (
    CandidateSnapshot,
    ObservationSnapshot,
    build_invalid_detection_records,
    build_bridge_records,
)


def _stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _same_stamp(first, second):
    return first.sec == second.sec and first.nanosec == second.nanosec


def _pose_tuple(pose):
    return (
        (pose.position.x, pose.position.y, pose.position.z),
        (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
    )


def _fill_pose(message, value):
    position, quaternion = value
    message.position.x, message.position.y, message.position.z = position
    (
        message.orientation.x, message.orientation.y,
        message.orientation.z, message.orientation.w,
    ) = quaternion


def _vector_tuple(message):
    return (message.x, message.y, message.z)


def _quaternion_multiply(first, second):
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _rotate(vector, quaternion):
    q = tuple(float(value) for value in quaternion)
    norm = math.sqrt(sum(value * value for value in q))
    q = tuple(value / norm for value in q)
    conjugate = (-q[0], -q[1], -q[2], q[3])
    rotated = _quaternion_multiply(
        _quaternion_multiply(q, (vector[0], vector[1], vector[2], 0.0)),
        conjugate,
    )
    return rotated[:3]


def _transform_pose_tuple(pose, transform):
    position, orientation = pose
    rotation = (
        transform.rotation.x, transform.rotation.y,
        transform.rotation.z, transform.rotation.w,
    )
    translated = _rotate(position, rotation)
    translated = (
        translated[0] + transform.translation.x,
        translated[1] + transform.translation.y,
        translated[2] + transform.translation.z,
    )
    return translated, _quaternion_multiply(rotation, orientation)


class McbTaskBridgeNode(Node):
    """Translate one coherent V2 observation without selecting a robot."""

    def __init__(self):
        super().__init__('mcb_task_bridge')
        self._declare_parameters()
        self._task_frame = str(self.get_parameter('task_frame').value)
        self._object_id = str(self.get_parameter('object_id').value)
        self._source_sensor = str(self.get_parameter('source_sensor').value)
        self._maximum_age = float(self.get_parameter('maximum_observation_age_sec').value)
        self._publish_invalid = bool(self.get_parameter('publish_invalid_observations').value)
        if not self._task_frame or not self._object_id or self._maximum_age <= 0.0:
            raise RuntimeError('task_frame/object_id/maximum_observation_age_sec invalid')

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._observation_pub = self.create_publisher(
            ObjectObservation,
            str(self.get_parameter('observation_topic').value), 10,
        )
        self._candidate_pub = self.create_publisher(
            GraspCandidateArray,
            str(self.get_parameter('candidate_topic').value), 10,
        )
        self._reset_measurement_cache()
        self._reset_candidate_cache()
        self._latest_detection = None
        self._measurement_valid = False
        self._grasp_feasible = False
        self._grasp_reason = 'NO_MEASUREMENT'
        self._distance = None
        self._quality = None

        self._create_subscriptions()
        self.create_timer(0.02, self._publish_ready)
        self.get_logger().info(
            'MCB task bridge started; publishes perception only and execution checks remain false'
        )

    def _declare_parameters(self):
        defaults = {
            'task_frame': 'world',
            'object_id': 'mcb_primary',
            'source_sensor': 'robot3_overhead_rgbd',
            'observation_topic': '/task_perception/object_observations',
            'candidate_topic': '/task_perception/grasp_candidates',
            'maximum_observation_age_sec': 0.5,
            'publish_invalid_observations': True,
            'detection_topic': '/vision/mcb/detection_2d',
            'measurement_valid_topic': '/vision/mcb/measurement_valid',
            'pose_topic': '/vision/mcb/pose_3d',
            'size_topic': '/vision/mcb/size_3d',
            'long_axis_topic': '/vision/mcb/long_axis_3d',
            'short_axis_topic': '/vision/mcb/short_axis_3d',
            'surface_normal_topic': '/vision/mcb/surface_normal_3d',
            'distance_topic': '/vision/mcb/distance',
            'quality_topic': '/vision/mcb/measurement_quality',
            'grasp_feasible_topic': '/vision/mcb/grasp_feasible',
            'grasp_reason_topic': '/vision/mcb/grasp_reason',
            'candidate_pose_topic': '/vision/mcb/grasp_candidates',
            'candidate_pregrasp_topic': '/vision/mcb/grasp_candidate_pregrasp_poses',
            'candidate_retreat_topic': '/vision/mcb/grasp_candidate_retreat_poses',
            'candidate_contacts_topic': '/vision/mcb/grasp_candidate_contact_points',
            'candidate_metrics_topic': '/vision/mcb/grasp_candidate_metrics',
            'candidate_vectors_topic': '/vision/mcb/grasp_candidate_vectors',
            'candidate_types_topic': '/vision/mcb/grasp_candidate_types',
            'candidate_reasons_topic': '/vision/mcb/grasp_candidate_reasons',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _create_subscriptions(self):
        subscribe = self.create_subscription
        subscribe(Detection2DArray, self._topic('detection_topic'), self._on_detection, 10)
        subscribe(Bool, self._topic('measurement_valid_topic'), self._on_measurement_valid, 10)
        subscribe(PoseStamped, self._topic('pose_topic'), self._on_pose, 10)
        subscribe(Vector3Stamped, self._topic('size_topic'), lambda msg: self._on_stamped('size', msg), 10)
        subscribe(Vector3Stamped, self._topic('long_axis_topic'), lambda msg: self._on_stamped('long_axis', msg), 10)
        subscribe(Vector3Stamped, self._topic('short_axis_topic'), lambda msg: self._on_stamped('short_axis', msg), 10)
        subscribe(Vector3Stamped, self._topic('surface_normal_topic'), lambda msg: self._on_stamped('surface_normal', msg), 10)
        subscribe(Float32, self._topic('distance_topic'), self._on_distance, 10)
        subscribe(Float32MultiArray, self._topic('quality_topic'), self._on_quality, 10)
        subscribe(Bool, self._topic('grasp_feasible_topic'), lambda msg: setattr(self, '_grasp_feasible', bool(msg.data)), 10)
        subscribe(String, self._topic('grasp_reason_topic'), lambda msg: setattr(self, '_grasp_reason', str(msg.data)), 10)
        subscribe(PoseArray, self._topic('candidate_pose_topic'), self._on_candidate_poses, 10)
        subscribe(PoseArray, self._topic('candidate_pregrasp_topic'), lambda msg: self._on_candidate_stamped('pregrasps', msg), 10)
        subscribe(PoseArray, self._topic('candidate_retreat_topic'), lambda msg: self._on_candidate_stamped('retreats', msg), 10)
        subscribe(PoseArray, self._topic('candidate_contacts_topic'), lambda msg: self._on_candidate_stamped('contacts', msg), 10)
        subscribe(Float32MultiArray, self._topic('candidate_metrics_topic'), lambda msg: setattr(self, '_candidate_metrics', tuple(msg.data)), 10)
        subscribe(Float32MultiArray, self._topic('candidate_vectors_topic'), lambda msg: setattr(self, '_candidate_vectors', tuple(msg.data)), 10)
        subscribe(String, self._topic('candidate_types_topic'), lambda msg: setattr(self, '_candidate_types', tuple(msg.data.splitlines())), 10)
        subscribe(String, self._topic('candidate_reasons_topic'), lambda msg: setattr(self, '_candidate_reasons', tuple(msg.data.splitlines())), 10)

    def _topic(self, name):
        value = str(self.get_parameter(name).value)
        if not value:
            raise RuntimeError(name + ' must not be empty')
        return value

    def _reset_measurement_cache(self):
        self._pose = self._size = None
        self._long_axis = self._short_axis = self._surface_normal = None
        self._distance = self._quality = None
        self._published_measurement_stamp = None

    def _reset_candidate_cache(self):
        self._candidate_poses = self._candidate_pregrasps = None
        self._candidate_retreats = self._candidate_contacts = None
        self._candidate_metrics = self._candidate_vectors = None
        self._candidate_types = self._candidate_reasons = None
        self._published_candidate_stamp = None

    def _on_detection(self, message):
        self._latest_detection = message
        if not message.detections:
            if self._publish_invalid:
                self._publish_invalid_detection(message, 'NO_DETECTION')
            return
        if len(message.detections) != 1:
            if self._publish_invalid:
                self._publish_invalid_detection(message, 'AMBIGUOUS_DETECTION')

    def _publish_invalid_detection(self, detection, reason):
        output = build_invalid_detection_records(
            _stamp_seconds(detection.header.stamp), self._task_frame, reason,
        )
        self._publish_records(output, detection.header.stamp)

    def _on_measurement_valid(self, message):
        self._measurement_valid = bool(message.data)

    def _on_pose(self, message):
        self._reset_measurement_cache()
        self._pose = message

    def _on_stamped(self, name, message):
        setattr(self, '_' + name, message)

    def _on_distance(self, message):
        self._distance = float(message.data)

    def _on_quality(self, message):
        self._quality = tuple(float(value) for value in message.data)

    def _on_candidate_poses(self, message):
        self._reset_candidate_cache()
        self._candidate_poses = message
        if not message.poses:
            empty = GraspCandidateArray(header=message.header, object_id=self._object_id)
            self._candidate_pub.publish(empty)
            self._published_candidate_stamp = _stamp_seconds(message.header.stamp)

    def _on_candidate_stamped(self, name, message):
        setattr(self, '_candidate_' + name, message)

    def _measurement_ready(self):
        stamped = (
            self._pose, self._size, self._long_axis,
            self._short_axis, self._surface_normal,
        )
        return (
            all(item is not None for item in stamped)
            and self._distance is not None and self._quality is not None
            and all(_same_stamp(self._pose.header.stamp, item.header.stamp) for item in stamped[1:])
        )

    def _publish_ready(self):
        if not self._measurement_ready():
            return
        stamp_value = _stamp_seconds(self._pose.header.stamp)
        if self._published_measurement_stamp == stamp_value:
            return
        detection = self._latest_detection
        if detection is None or len(detection.detections) != 1:
            return
        if abs(_stamp_seconds(detection.header.stamp) - stamp_value) > self._maximum_age:
            return
        selected = detection.detections[0]
        confidence = selected.results[0].hypothesis.score if selected.results else 0.0
        orientation_valid = selected.id == 'orientation_valid'
        quality_score = self._quality[3] if len(self._quality) > 3 else 0.0
        snapshot = ObservationSnapshot(
            stamp_sec=stamp_value, frame_id=self._pose.header.frame_id,
            detected=True, orientation_valid=orientation_valid,
            measurement_valid=self._measurement_valid,
            confidence=float(confidence), pose=_pose_tuple(self._pose.pose),
            size_m=_vector_tuple(self._size.vector),
            long_axis=_vector_tuple(self._long_axis.vector),
            short_axis=_vector_tuple(self._short_axis.vector),
            surface_normal=_vector_tuple(self._surface_normal.vector),
            distance_m=self._distance, measurement_quality=quality_score,
            status_reasons=() if self._measurement_valid else (self._grasp_reason,),
        )
        candidate_snapshots = self._candidate_snapshots(snapshot)
        transformed, transformed_candidates, transform_available = self._transform_snapshot(
            snapshot, candidate_snapshots, self._pose.header.stamp
        )
        output = build_bridge_records(
            transformed, transformed_candidates,
            _stamp_seconds(self.get_clock().now().to_msg()),
            self._maximum_age, self._task_frame,
            transform_available=transform_available,
        )
        self._publish_records(output, self._pose.header.stamp)
        self._published_measurement_stamp = stamp_value

    def _candidate_snapshots(self, observation):
        arrays = (
            self._candidate_poses, self._candidate_pregrasps,
            self._candidate_retreats, self._candidate_contacts,
        )
        if not self._measurement_valid or any(item is None for item in arrays):
            return ()
        if any(not _same_stamp(self._pose.header.stamp, item.header.stamp) for item in arrays):
            return ()
        count = len(self._candidate_poses.poses)
        if not count:
            return ()
        if (
            self._candidate_metrics is None or len(self._candidate_metrics) != count * 6
            or self._candidate_vectors is None or len(self._candidate_vectors) != count * 6
            or len(self._candidate_pregrasps.poses) != count
            or len(self._candidate_retreats.poses) != count
            or len(self._candidate_contacts.poses) != count * 2
            or self._candidate_types is None or len(self._candidate_types) != count
            or self._candidate_reasons is None or len(self._candidate_reasons) != count
        ):
            return ()
        result = []
        for index in range(count):
            metrics = self._candidate_metrics[index * 6:(index + 1) * 6]
            vectors = self._candidate_vectors[index * 6:(index + 1) * 6]
            grasp_type = self._candidate_types[index]
            closing = observation.short_axis if 'short_side' in grasp_type else observation.long_axis
            result.append(CandidateSnapshot(
                candidate_id='{0}:{1}:{2}'.format(self._object_id, index, grasp_type),
                grasp_type=grasp_type,
                pregrasp_pose=_pose_tuple(self._candidate_pregrasps.poses[index]),
                grasp_pose=_pose_tuple(self._candidate_poses.poses[index]),
                retreat_pose=_pose_tuple(self._candidate_retreats.poses[index]),
                approach_vector=tuple(vectors[:3]), closing_axis=closing,
                contact_points=(
                    _pose_tuple(self._candidate_contacts.poses[index * 2])[0],
                    _pose_tuple(self._candidate_contacts.poses[index * 2 + 1])[0],
                ),
                required_opening_m=metrics[1], score=metrics[0],
                geometric_feasible=bool(metrics[5]),
                feasibility_reason=self._candidate_reasons[index],
                constraints=('GEOMETRY_ONLY', 'IK_NOT_CHECKED', 'COLLISION_NOT_CHECKED'),
            ))
        return tuple(result)

    def _transform_snapshot(self, snapshot, candidates, stamp):
        if snapshot.frame_id == self._task_frame:
            return snapshot, candidates, True
        try:
            transform = self._tf_buffer.lookup_transform(
                self._task_frame, snapshot.frame_id, rclpy.time.Time.from_msg(stamp),
                timeout=Duration(seconds=0.1),
            ).transform
        except TransformException:
            return snapshot, (), False
        rotation = (
            transform.rotation.x, transform.rotation.y,
            transform.rotation.z, transform.rotation.w,
        )
        transformed = ObservationSnapshot(
            **{
                **snapshot.__dict__, 'frame_id': self._task_frame,
                'pose': _transform_pose_tuple(snapshot.pose, transform),
                'long_axis': _rotate(snapshot.long_axis, rotation),
                'short_axis': _rotate(snapshot.short_axis, rotation),
                'surface_normal': _rotate(snapshot.surface_normal, rotation),
            }
        )
        converted = []
        for item in candidates:
            converted.append(CandidateSnapshot(**{
                **item.__dict__,
                'pregrasp_pose': _transform_pose_tuple(item.pregrasp_pose, transform),
                'grasp_pose': _transform_pose_tuple(item.grasp_pose, transform),
                'retreat_pose': _transform_pose_tuple(item.retreat_pose, transform),
                'approach_vector': _rotate(item.approach_vector, rotation),
                'closing_axis': _rotate(item.closing_axis, rotation),
                'contact_points': tuple(
                    _transform_pose_tuple((point, (0.0, 0.0, 0.0, 1.0)), transform)[0]
                    for point in item.contact_points
                ),
            }))
        return transformed, tuple(converted), True

    def _publish_records(self, output, stamp):
        record = output.observation
        message = ObjectObservation()
        message.header.stamp = stamp
        message.header.frame_id = record['frame_id']
        message.observation_id = '{0}:{1}.{2:09d}'.format(
            self._object_id, stamp.sec, stamp.nanosec
        )
        message.object_id = self._object_id
        message.class_name = 'mcb'
        message.source_sensor = self._source_sensor
        message.confidence = record['confidence']
        message.detected = record['detected']
        message.orientation_valid = record['orientation_valid']
        message.measurement_valid = record['measurement_valid']
        _fill_pose(message.pose, record['pose'])
        message.size = Vector3(**dict(zip(('x', 'y', 'z'), record['size_m'])))
        for name in ('long_axis', 'short_axis', 'surface_normal'):
            setattr(message, name, Vector3(**dict(zip(('x', 'y', 'z'), record[name]))))
        message.distance_m = record['distance_m']
        message.measurement_quality = record['measurement_quality']
        message.status_reasons = list(record['status_reasons'])
        self._observation_pub.publish(message)

        array = GraspCandidateArray(header=message.header, object_id=self._object_id)
        for item in output.candidates:
            candidate = GraspCandidate()
            candidate.header = message.header
            candidate.candidate_id = item['candidate_id']
            candidate.object_id = self._object_id
            candidate.grasp_type = item['grasp_type']
            _fill_pose(candidate.pregrasp_pose, item['pregrasp_pose'])
            _fill_pose(candidate.grasp_pose, item['grasp_pose'])
            _fill_pose(candidate.retreat_pose, item['retreat_pose'])
            candidate.approach_vector = Vector3(**dict(zip(('x', 'y', 'z'), item['approach_vector'])))
            candidate.closing_axis = Vector3(**dict(zip(('x', 'y', 'z'), item['closing_axis'])))
            for index, point in enumerate(item['contact_points']):
                candidate.contact_points[index].x = point[0]
                candidate.contact_points[index].y = point[1]
                candidate.contact_points[index].z = point[2]
            candidate.required_opening_m = item['required_opening_m']
            candidate.score = item['score']
            candidate.geometric_feasible = item['geometric_feasible']
            candidate.ik_checked = False
            candidate.collision_checked = False
            candidate.feasibility_reason = item['feasibility_reason']
            candidate.constraints = list(item['constraints'])
            array.candidates.append(candidate)
        self._candidate_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = McbTaskBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
