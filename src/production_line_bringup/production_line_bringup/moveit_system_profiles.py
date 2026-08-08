"""Validate the three-system MoveIt configuration contract without ROS writes."""

from pathlib import Path

import yaml


REQUIRED_SYSTEMS = {
    'robot1_moveit',
    'robot2_robot3_joint_moveit',
    'mobile_arm_moveit',
}
REQUIRED_ROBOTS = {'robot1', 'robot2', 'robot3', 'mobile_arm'}


class ProfileValidationError(ValueError):
    def __init__(self, reasons):
        self.reasons = tuple(dict.fromkeys(str(reason) for reason in reasons))
        super().__init__(';'.join(self.reasons))


def _nonempty(mapping, key):
    return bool(str(mapping.get(key, '')).strip())


def validate_moveit_system_profiles(data, available_frames=None):
    """Return a valid profile or raise stable structural reason codes."""

    reasons = []
    if not isinstance(data, dict) or data.get('schema_version') != 1:
        reasons.append('SCHEMA_VERSION_INVALID')
        raise ProfileValidationError(reasons)
    systems = data.get('moveit_systems')
    robots = data.get('robots')
    if not isinstance(systems, dict):
        reasons.append('MOVEIT_SYSTEMS_MAPPING_REQUIRED')
        systems = {}
    if not isinstance(robots, dict):
        reasons.append('ROBOTS_MAPPING_REQUIRED')
        robots = {}
    for unexpected in set(systems) - REQUIRED_SYSTEMS:
        reasons.append('UNEXPECTED_MOVEIT_SYSTEM')
    if set(systems) != REQUIRED_SYSTEMS:
        reasons.append('THREE_MOVEIT_SYSTEMS_REQUIRED')
    if set(robots) != REQUIRED_ROBOTS:
        reasons.append('FOUR_ROBOT_PROFILES_REQUIRED')

    namespaces = []
    move_group_nodes = []
    for system_id, system in systems.items():
        if not isinstance(system, dict):
            reasons.append('SYSTEM_MAPPING_REQUIRED')
            continue
        if not isinstance(system.get('enabled'), bool):
            reasons.append('SYSTEM_ENABLED_BOOL_REQUIRED')
        if system.get('execution_enabled') is not False:
            reasons.append('EXECUTION_MUST_BE_DISABLED')
        for key in (
            'type', 'namespace', 'move_group_node',
            'robot_description_parameter',
            'robot_description_semantic_parameter',
        ):
            if not _nonempty(system, key):
                reasons.append('EMPTY_SYSTEM_FIELD')
        namespace = str(system.get('namespace', '')).strip()
        node = str(system.get('move_group_node', '')).strip()
        if namespace:
            namespaces.append(namespace)
        if node:
            move_group_nodes.append(node)
        groups = system.get('planning_groups')
        if not isinstance(groups, dict) or not groups:
            reasons.append('PLANNING_GROUPS_REQUIRED')
        elif any(not str(value).strip() for value in groups.values()):
            reasons.append('EMPTY_PLANNING_GROUP')

    if len(namespaces) != len(set(namespaces)):
        reasons.append('DUPLICATE_SYSTEM_NAMESPACE')
    if len(move_group_nodes) != len(set(move_group_nodes)):
        reasons.append('DUPLICATE_MOVE_GROUP_NODE')

    robot1_system = systems.get('robot1_moveit', {})
    if (
        robot1_system.get('type') != 'standalone_arm'
        or robot1_system.get('member_robots') != ['robot1']
    ):
        reasons.append('ROBOT1_STANDALONE_SYSTEM_INVALID')

    joint = systems.get('robot2_robot3_joint_moveit', {})
    if joint.get('type') != 'joint_multi_arm':
        reasons.append('JOINT_MULTI_ARM_TYPE_REQUIRED')
    if set(joint.get('member_robots', ())) != {'robot2', 'robot3'}:
        reasons.append('JOINT_MULTI_ARM_MEMBERS_INVALID')
    joint_groups = joint.get('planning_groups', {})
    if set(joint_groups) != {'robot2_arm', 'robot3_arm', 'dual_arm'}:
        reasons.append('JOINT_MULTI_ARM_GROUPS_REQUIRED')

    mobile_system = systems.get('mobile_arm_moveit', {})
    if (
        mobile_system.get('type') != 'standalone_mobile_manipulator'
        or mobile_system.get('member_robots') != ['mobile_arm']
    ):
        reasons.append('MOBILE_STANDALONE_SYSTEM_INVALID')
    if mobile_system.get('enabled') is not False:
        navigation = mobile_system.get('navigation', {})
        if not all(_nonempty(navigation, key) for key in ('global_frame', 'odom_frame', 'base_frame')):
            reasons.append('MOBILE_NAVIGATION_FIELDS_REQUIRED')

    for robot_id, robot in robots.items():
        if not isinstance(robot, dict):
            reasons.append('ROBOT_MAPPING_REQUIRED')
            continue
        for key in (
            'moveit_system', 'base_frame', 'tool_frame',
            'controller_manager', 'arm_controller', 'gripper_controller',
        ):
            if not _nonempty(robot, key):
                reasons.append('EMPTY_ROBOT_FIELD')
        if robot.get('moveit_system') not in systems:
            reasons.append('UNKNOWN_ROBOT_MOVEIT_SYSTEM')
        if 'mcb' not in robot.get('accepts_classes', ()):
            reasons.append('MCB_CLASS_NOT_ACCEPTED')

    if robots.get('robot1', {}).get('moveit_system') != 'robot1_moveit':
        reasons.append('ROBOT1_SYSTEM_REFERENCE_INVALID')
    for robot_id in ('robot2', 'robot3'):
        robot = robots.get(robot_id, {})
        if robot.get('moveit_system') != 'robot2_robot3_joint_moveit':
            reasons.append('ROBOT2_ROBOT3_SHARED_SYSTEM_REQUIRED')
        if 'move_group' in robot or 'move_group_node' in robot:
            reasons.append('PER_ROBOT_MOVE_GROUP_FORBIDDEN')
    if (
        robots.get('robot2', {}).get('controller_manager')
        == robots.get('robot3', {}).get('controller_manager')
    ):
        reasons.append('ROBOT2_ROBOT3_CONTROLLER_MANAGERS_MUST_DIFFER')
    if robots.get('mobile_arm', {}).get('moveit_system') != 'mobile_arm_moveit':
        reasons.append('MOBILE_SYSTEM_REFERENCE_INVALID')

    if available_frames is not None:
        available_frames = set(available_frames)
        for robot_id, robot in robots.items():
            system = systems.get(robot.get('moveit_system'), {})
            if system.get('enabled'):
                for key in ('base_frame', 'tool_frame'):
                    if robot.get(key) not in available_frames:
                        reasons.append('ENABLED_ROBOT_FRAME_UNAVAILABLE')

    if reasons:
        raise ProfileValidationError(reasons)
    return data


def load_moveit_system_profiles(path, available_frames=None):
    path = Path(path)
    with path.open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    return validate_moveit_system_profiles(data, available_frames=available_frames)
