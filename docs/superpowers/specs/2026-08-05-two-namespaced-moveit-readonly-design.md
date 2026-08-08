# Two Namespaced Read-Only MoveIt Systems Design

## Goal

Add a separate, non-production launch path that can run Robot1's standalone
MoveIt system and the shared Robot2+Robot3 MoveIt system concurrently as:

- `/robot1_moveit/move_group`
- `/robot2_robot3_moveit/move_group`

Both systems must expose isolated MoveIt parameters, actions, services, and
planning-scene topics while trajectory execution remains disabled. The launch
path must never start or command robots, grippers, mobile bases, controllers,
or Nav2.

## Existing Cause

`ur5e_gripper_moveit.launch.py` creates an unnamed and unnamespaced
`move_group` node. `robot2_robot3_moveit.launch.py` explicitly names its node
`move_group` but also gives it no namespace. Both therefore resolve to the
root node `/move_group`, and their relative MoveIt interfaces collide.

The joint Robot2+Robot3 MoveIt controller mapping already uses absolute
controller names below `/robot2` and `/robot3`. Robot1's current
`moveit_controllers.yaml` uses relative controller names, which would resolve
below `/robot1_moveit` after namespacing and would no longer point at the
existing Robot1 controllers.

## Architecture

Create two focused launch files in `ur5e_gripper_moveit_config`. Each launch
constructs exactly one `move_group` with its own robot model, semantic model,
kinematics, planning pipeline, planning-scene monitor, controller mapping, and
`use_sim_time` parameter. Each accepts `moveit_namespace`,
`allow_trajectory_execution`, and `start_rviz`; the defaults are the required
namespace, `false`, and `false` respectively.

Create a Robot1-specific MoveIt controller mapping whose controller names are
absolute while each action namespace remains relative to its controller. The
target semantics, expressed using the current
`moveit_simple_controller_manager` YAML schema, are:

- Robot1 arm: `name: /robot1/ur5e_arm_controller`,
  `action_ns: follow_joint_trajectory`
- Robot1 gripper: `name: /robot1/gripper_controller`,
  `action_ns: gripper_cmd`

Reuse the existing joint Robot2+Robot3 controller mapping, whose target
semantics are:

- Robot2 arm: `name: /robot2/left_ur5e_arm_controller`,
  `action_ns: follow_joint_trajectory`
- Robot2 gripper: `name: /robot2/left_gripper_controller`,
  `action_ns: gripper_cmd`
- Robot3 arm: `name: /robot3/right_ur5e_arm_controller`,
  `action_ns: follow_joint_trajectory`
- Robot3 gripper: `name: /robot3/right_gripper_controller`,
  `action_ns: gripper_cmd`

The implementation must follow the schema actually accepted by the locally
installed MoveIt controller-manager plugin and the existing YAML structure.
It must not encode a complete action path simultaneously as both a controller
name and an `action_ns`. Online inspection must confirm that the resolved
actions are exactly:

- `/robot1/ur5e_arm_controller/follow_joint_trajectory`
- `/robot1/gripper_controller/gripper_cmd`
- `/robot2/left_ur5e_arm_controller/follow_joint_trajectory`
- `/robot2/left_gripper_controller/gripper_cmd`
- `/robot3/right_ur5e_arm_controller/follow_joint_trajectory`
- `/robot3/right_gripper_controller/gripper_cmd`

No resolved controller action may be polluted by a MoveIt namespace, including
`/robot1_moveit/robot1/...`, `/robot2_robot3_moveit/robot2/...`, or
`/robot2_robot3_moveit/robot3/...`.

Create `two_moveit_systems_readonly.launch.py` in
`production_line_bringup`. It conditionally includes the two new MoveIt
launches and includes the existing read-only status publisher. It does not
include production simulation, robot-state publishers, controller managers,
controller spawners, gripper nodes, mobile-arm components, Nav2, RViz by
default, smoke tests, pick nodes, or trajectory clients.

The joint MoveIt launch consumes the existing
`/joint_states` source. The Robot1 launch consumes the existing
global `/joint_states` source used by the production robot. Neither launch
starts a state publisher or joint-state filter. TF continues to come from the
already-running production robot-state publishers.

Before either MoveIt launch is started for online acceptance, inspect both
JointState sources. Each topic must exist and have type
`sensor_msgs/msg/JointState`; existence of the topic name alone is not
sufficient. Read a message without publishing or commanding anything and
verify its `name` field. `/joint_states` must contain the complete joint set
required by `ur_manipulator`. `/joint_states` must simultaneously
contain the complete joint sets required by both `left_ur_manipulator` and
`right_ur_manipulator`.

If a required topic is absent or has the wrong type, stop online acceptance
and report `JOINT_STATE_SOURCE_UNAVAILABLE`. If any required joint name is
absent, stop online acceptance and report `JOINT_NAMES_INCOMPLETE`. A failed
JointState prerequisite must never be reported as an online-available dual
MoveIt system.

## Namespace and Model Contracts

Robot1 retains one standalone semantic model containing the
`ur_manipulator` arm group. Its descriptions are node-local parameters on
`/robot1_moveit/move_group`.

Robot2 and Robot3 retain one combined URDF, one combined SRDF, one combined
kinematics configuration, and one planning scene on
`/robot2_robot3_moveit/move_group`. The combined semantic model contains
`left_ur_manipulator`, `right_ur_manipulator`, and `dual_arm`. No
`/robot2_moveit/move_group` or `/robot3_moveit/move_group` is created.

All MoveIt-relative interfaces must resolve below the owning MoveIt namespace.
Online verification will enumerate actual Humble action, service, and topic
names rather than assuming them. Any remaining absolute global MoveIt
interface collision is a failed acceptance result and must be reported.

## Execution Safety

Both new launch files declare `allow_trajectory_execution` with default
`false` and pass its typed Boolean value to `move_group`. The aggregate launch
also defaults it to `false` and forwards it to both systems. Online acceptance
must read the actual parameter from each node and confirm it is false.

Controller mappings are loaded only so their resolved paths can be validated.
No action goal is sent. The status publisher remains graph/parameter-read-only
and cannot create MoveIt, trajectory, gripper, navigation, or controller
clients. Every profile's `execution_enabled` remains false.

## Production Compatibility

The existing production launch files remain unchanged. The new aggregate
launch assumes the production simulation, robot-state publishers, joint-state
sources, TF publishers, and controller managers are already online. It does
not duplicate any of them. `mobile_arm_moveit` remains a disabled independent
template with navigation disabled.

The existing production asset `dg_mcb_2p`, `dg_mcb_outfeed_test`, and
`outfeed_photoeye` are outside the implementation scope and must not be
modified, moved, or deleted.

## Status Profile Update

Static implementation does not justify changing availability claims. Remove
`LEGACY_ROOT_MOVE_GROUP_NAMESPACE_CONFLICT` and update the profile source
launches only after both new `move_group` nodes have run concurrently and the
online isolation checks pass. If online acceptance cannot run or any isolation
check fails, preserve the conflict reasons and do not claim either system is
available.

## Testing and Acceptance

Use test-driven development: add static contract tests first, run them in the
container, and confirm they fail because the new files and contracts are
missing. Implement the minimum launch/configuration changes, then rerun the
focused tests and all existing suites.

Static tests cover file existence, namespace defaults, distinct node names,
absence of root or split MoveIt nodes, required planning groups, shared joint
semantic/planning-scene topology, absolute controller paths, execution disabled
by default, aggregate launch exclusions, read-only status behavior, and
protected production assets.

Verification runs exclusively inside `humble3_moveit` and includes Python
compilation, all relevant unit tests, the four-package colcon build, a fresh
environment source, and `git diff --check`.

Online acceptance starts only the new aggregate launch after production state
publishers, typed and complete JointState sources, and controllers are
confirmed online. It reads the ROS graph, parameters, semantic XML, MoveIt
interfaces, JointState messages, and three controller-manager states. It sends
no MoveGroup goal, GetMotionPlan request, trajectory goal, gripper command,
controller switch, or navigation request. If production prerequisites are
absent, the result is explicitly reported as “未完成在线共存” together with
`JOINT_STATE_SOURCE_UNAVAILABLE` or `JOINT_NAMES_INCOMPLETE` when applicable.

## Success Criteria

Success requires all of the following:

- the original 198 tests do not regress and all new tests pass;
- the four selected packages build successfully;
- both required `move_group` nodes run concurrently;
- root and split `move_group` nodes are absent;
- descriptions, semantic groups, planning scenes, actions, services, and topics
  are isolated by the two MoveIt namespaces;
- controller action paths retain the `/robot1`, `/robot2`, and `/robot3`
  control namespaces;
- both actual `allow_trajectory_execution` values and every profile
  `execution_enabled` value are false;
- no prohibited command or production-asset change occurs.
