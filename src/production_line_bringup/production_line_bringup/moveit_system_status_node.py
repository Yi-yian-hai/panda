#!/usr/bin/env python3
"""Publish read-only availability for exactly three MoveIt system contracts."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.srv import ListParameters

from assembly_task_interfaces.msg import MoveItSystemStatus

from production_line_bringup.moveit_system_profiles import load_moveit_system_profiles
from production_line_bringup.moveit_system_status import derive_all_system_statuses


def _full_node_name(name, namespace):
    namespace = str(namespace).rstrip('/')
    return (namespace + '/' + str(name)).replace('//', '/') or '/'


class MoveItSystemStatusNode(Node):
    """Inspect graph/parameter names; never plan, execute, or control."""

    def __init__(self):
        super().__init__('moveit_system_status')
        default_profile = Path(
            get_package_share_directory('production_line_bringup')
        ) / 'config' / 'moveit_system_profiles.yaml'
        self.declare_parameter('profile_path', str(default_profile))
        self.declare_parameter(
            'status_topic', '/task_coordination/moveit_system_status'
        )
        self.declare_parameter('publish_period_sec', 1.0)
        self._profile = load_moveit_system_profiles(
            str(self.get_parameter('profile_path').value)
        )
        self._parameter_names = {}
        self._parameter_clients = {}
        self._parameter_futures = {}
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._publisher = self.create_publisher(
            MoveItSystemStatus,
            str(self.get_parameter('status_topic').value),
            qos,
        )
        period = float(self.get_parameter('publish_period_sec').value)
        if period <= 0.0:
            raise RuntimeError('publish_period_sec must be positive')
        self.create_timer(period, self._inspect_and_publish)
        self.get_logger().info(
            'MoveIt system status is read-only; execution_enabled is always false'
        )

    def _node_names(self):
        return {
            _full_node_name(name, namespace)
            for name, namespace in self.get_node_names_and_namespaces()
        }

    def _request_parameter_names(self, node_names):
        configured = (
            system['move_group_node']
            for system in self._profile['moveit_systems'].values()
            if system.get('enabled')
        )
        for node_name in configured:
            if node_name not in node_names:
                self._parameter_names.pop(node_name, None)
                continue
            future = self._parameter_futures.get(node_name)
            if future is not None and not future.done():
                continue
            client = self._parameter_clients.get(node_name)
            if client is None:
                client = self.create_client(
                    ListParameters,
                    node_name.rstrip('/') + '/list_parameters',
                )
                self._parameter_clients[node_name] = client
            if not client.service_is_ready():
                continue
            request = ListParameters.Request()
            request.prefixes = []
            request.depth = 10
            future = client.call_async(request)
            self._parameter_futures[node_name] = future
            future.add_done_callback(
                lambda completed, name=node_name: self._store_parameter_names(
                    name, completed
                )
            )

    def _store_parameter_names(self, node_name, future):
        try:
            response = future.result()
            self._parameter_names[node_name] = set(response.result.names)
        except Exception as exc:  # read-only graph races are non-fatal
            self._parameter_names.pop(node_name, None)
            self.get_logger().warning(
                'parameter inspection failed for {0}: {1}'.format(node_name, exc)
            )

    def _inspect_and_publish(self):
        node_names = self._node_names()
        self._request_parameter_names(node_names)
        stamp = self.get_clock().now().to_msg()
        frame = str(self._profile.get('task_frame', 'world'))
        for record in derive_all_system_statuses(
            self._profile, node_names, self._parameter_names
        ):
            message = MoveItSystemStatus()
            message.header.stamp = stamp
            message.header.frame_id = frame
            message.system_id = record['system_id']
            message.system_type = record['system_type']
            message.member_robots = record['member_robots']
            message.available_planning_groups = record['available_planning_groups']
            message.move_group_available = record['move_group_available']
            message.robot_description_available = record['robot_description_available']
            message.semantic_description_available = record['semantic_description_available']
            message.planning_scene_available = record['planning_scene_available']
            message.execution_enabled = False
            message.status_reasons = record['status_reasons']
            self._publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = MoveItSystemStatusNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
