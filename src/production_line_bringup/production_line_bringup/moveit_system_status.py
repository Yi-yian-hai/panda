"""Pure derivation of non-executing MoveIt system status records."""

from .moveit_system_profiles import validate_moveit_system_profiles


def derive_system_status(system_id, system, node_names, parameter_names_by_node):
    """Derive status using graph and parameter-name snapshots only."""

    node_names = set(node_names)
    reasons = list(str(value) for value in system.get('status_reasons', ()))
    enabled = bool(system.get('enabled', False))
    node_name = str(system.get('move_group_node', ''))
    move_group_available = enabled and node_name in node_names
    parameter_names = set(parameter_names_by_node.get(node_name, ()))
    description_name = str(system.get('robot_description_parameter', ''))
    semantic_name = str(system.get('robot_description_semantic_parameter', ''))
    description_available = move_group_available and description_name in parameter_names
    semantic_available = move_group_available and semantic_name in parameter_names
    planning_scene_available = (
        move_group_available
        and description_available
        and semantic_available
        and 'publish_planning_scene' in parameter_names
    )
    if not enabled:
        reasons.append('DISABLED_PROFILE')
        move_group_available = False
        description_available = False
        semantic_available = False
        planning_scene_available = False
    else:
        if not move_group_available:
            reasons.append('MOVE_GROUP_UNAVAILABLE')
        if move_group_available and not description_available:
            reasons.append('ROBOT_DESCRIPTION_UNAVAILABLE')
        if move_group_available and not semantic_available:
            reasons.append('SEMANTIC_DESCRIPTION_UNAVAILABLE')
        if move_group_available and not planning_scene_available:
            reasons.append('PLANNING_SCENE_UNAVAILABLE')
    return {
        'system_id': str(system_id),
        'system_type': str(system.get('type', '')),
        'member_robots': list(system.get('member_robots', ())),
        'available_planning_groups': list(
            system.get('planning_groups', {}).values()
        ) if enabled else [],
        'move_group_available': bool(move_group_available),
        'robot_description_available': bool(description_available),
        'semantic_description_available': bool(semantic_available),
        'planning_scene_available': bool(planning_scene_available),
        # This status package is intentionally incapable of enabling execution.
        'execution_enabled': False,
        'status_reasons': list(dict.fromkeys(reasons)),
    }


def derive_all_system_statuses(profile, node_names, parameter_names_by_node):
    """Validate and derive exactly the three configured system records."""

    profile = validate_moveit_system_profiles(profile)
    return [
        derive_system_status(system_id, system, node_names, parameter_names_by_node)
        for system_id, system in profile['moveit_systems'].items()
    ]
