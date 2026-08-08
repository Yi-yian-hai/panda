# Two Namespaced Read-Only MoveIt Systems Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a non-production, execution-disabled launch path for concurrent `/robot1_moveit/move_group` and `/robot2_robot3_moveit/move_group` operation.

**Architecture:** Two focused launch files each construct one namespaced `move_group` with node-local descriptions and isolated relative MoveIt interfaces. An aggregate bringup launch includes those nodes plus the existing read-only status node, while absolute controller names preserve the independent `/robot1`, `/robot2`, and `/robot3` ros2_control namespaces.

**Tech Stack:** ROS 2 Humble launch Python, MoveIt 2 `move_group`, `moveit_simple_controller_manager`, YAML, Python `unittest`/`pytest`, colcon.

## Global Constraints

- Run every ROS, Python test, colcon, launch, and online verification command inside Docker container `humble3_moveit` at `/root/ros2_ws/ur5e_grasp_ws`.
- Do not send MoveGroup goals, GetMotionPlan requests, trajectory goals, gripper commands, controller switches, or Nav2 requests.
- Do not start robots, grippers, mobile bases, controller managers, controller spawners, or mobile-arm MoveIt.
- Do not modify `outfeed_photoeye`, production `dg_mcb_2p`, or delete `dg_mcb_outfeed_test`.
- Do not commit or push.
- Preserve the existing production launch files.
- Keep every MoveIt profile `execution_enabled: false`.

---

### Task 1: Static namespace and safety contract tests

**Files:**
- Create: `src/production_line_bringup/test/test_two_moveit_systems_readonly.py`
- Inspect: `src/ur5e_gripper_moveit_config/srdf/ur5e_gripper.srdf.xacro`
- Inspect: `src/ur5e_gripper_moveit_config/srdf/robot2_robot3_moveit.srdf.xacro`

**Interfaces:**
- Consumes: the approved design and existing SRDF/controller schemas.
- Produces: executable static contracts for three new launch files and one Robot1 controller YAML.

- [ ] **Step 1: Write tests that name the production break**

  Add tests which load YAML and launch modules as data, asserting observable
  configuration contracts: required files exist; launch arguments default to
  the two required namespaces and `false`; each launch creates one distinct
  namespaced `move_group`; aggregate includes only the two MoveIt launches and
  status launch; no root/split/mobile/controller/gripper/navigation/execution
  nodes are produced; Robot1 and joint SRDF group sets are correct; Robot2 and
  Robot3 share one semantic parameter and planning scene; controller names and
  `action_ns` fields resolve to the six literal expected actions without
  MoveIt namespace prefixes; the status source contains no action/control
  client tokens; protected outfeed tests remain present.

- [ ] **Step 2: Run focused RED test**

  Run inside the container:

  ```bash
  python3 -m unittest src/production_line_bringup/test/test_two_moveit_systems_readonly.py -v
  ```

  Expected: FAIL because the three launch files and Robot1 namespaced
  controller mapping do not yet exist.

- [ ] **Step 3: Confirm the failure is specific**

  Confirm the failure names the missing artifacts, not an import, Docker,
  ROS environment, or fixture error. Correct the test harness if necessary and
  rerun until the expected missing-feature failure is observed.

---

### Task 2: Robot1 namespaced MoveIt launch

**Files:**
- Create: `src/ur5e_gripper_moveit_config/config/robot1_namespaced_moveit_controllers.yaml`
- Create: `src/ur5e_gripper_moveit_config/launch/robot1_moveit_namespaced.launch.py`
- Test: `src/production_line_bringup/test/test_two_moveit_systems_readonly.py`

**Interfaces:**
- Consumes: existing Robot1 URDF/SRDF, kinematics, joint limits, OMPL, sensors configuration, `/joint_states` and global TF.
- Produces: arguments `moveit_namespace`, `allow_trajectory_execution`, `use_sim_time`, `start_rviz`; node `/robot1_moveit/move_group`.

- [ ] **Step 1: Add the exact controller mapping**

  Use the existing `moveit_simple_controller_manager` schema with
  `controller_names` equal to `/robot1/ur5e_arm_controller` and
  `/robot1/gripper_controller`; keep `action_ns` equal to
  `follow_joint_trajectory` and `gripper_cmd`. Preserve the existing joint
  lists and controller types.

- [ ] **Step 2: Implement the minimal Robot1 launch**

  Construct the existing Robot1 description, semantic, kinematics, planning,
  controller, trajectory-execution, planning-scene-monitor, and sensor
  parameters. Create exactly one `moveit_ros_move_group/move_group` node with
  `name='move_group'`, `namespace=LaunchConfiguration('moveit_namespace')`,
  explicit `joint_states -> /joint_states` remapping, and typed Boolean
  `allow_trajectory_execution`. Declare `start_rviz=false` but do not create an
  RViz node in this headless safety launch.

- [ ] **Step 3: Run focused tests**

  Expected: Robot1-specific assertions pass; joint and aggregate artifacts
  remain the only expected failures.

---

### Task 3: Joint Robot2+Robot3 namespaced MoveIt launch

**Files:**
- Create: `src/ur5e_gripper_moveit_config/launch/robot2_robot3_moveit_namespaced.launch.py`
- Reuse: `src/ur5e_gripper_moveit_config/config/robot2_robot3_moveit_controllers.yaml`
- Test: `src/production_line_bringup/test/test_two_moveit_systems_readonly.py`

**Interfaces:**
- Consumes: combined Robot2+Robot3 URDF/SRDF/kinematics/OMPL configuration, warehouse layout, `/joint_states`, and global TF.
- Produces: arguments `moveit_namespace`, `allow_trajectory_execution`, `use_sim_time`, `start_rviz`; node `/robot2_robot3_moveit/move_group`.

- [ ] **Step 1: Implement the joint launch without legacy helpers**

  Reuse the existing layout and combined-description construction. Create only
  one namespaced `move_group`; do not create the joint-state filter, smoke,
  follower, pick, RViz, robot, gripper, or controller nodes. Remap
  `joint_states` to `/joint_states` and pass typed Boolean
  execution and simulation-time parameters.

- [ ] **Step 2: Verify controller schema and resolution statically**

  Load the YAML and require these literal schema pairs:

  - `name: /robot2/left_ur5e_arm_controller`,
    `action_ns: follow_joint_trajectory`
  - `name: /robot2/left_gripper_controller`, `action_ns: gripper_cmd`
  - `name: /robot3/right_ur5e_arm_controller`,
    `action_ns: follow_joint_trajectory`
  - `name: /robot3/right_gripper_controller`, `action_ns: gripper_cmd`

  Join each controller name with its relative `action_ns` and assert the four
  resolved actions exactly match the approved `/robot2/...` and `/robot3/...`
  paths and contain no MoveIt namespace.

- [ ] **Step 3: Run focused tests**

  Expected: both MoveIt launch contracts pass; only aggregate-launch assertions
  remain failing.

---

### Task 4: Aggregate read-only launch and profile source contracts

**Files:**
- Create: `src/production_line_bringup/launch/two_moveit_systems_readonly.launch.py`
- Modify only after successful online acceptance: `src/production_line_bringup/config/moveit_system_profiles.yaml`
- Test: `src/production_line_bringup/test/test_two_moveit_systems_readonly.py`

**Interfaces:**
- Consumes: the two new MoveIt launches and existing `moveit_system_status.launch.py`.
- Produces: aggregate arguments `use_sim_time=true`, `start_robot1_moveit=true`, `start_robot2_robot3_moveit=true`, `allow_trajectory_execution=false`, `start_rviz=false`.

- [ ] **Step 1: Implement conditional includes**

  Include each namespaced launch under its Boolean start condition and forward
  the exact namespace, execution, simulation-time, and RViz arguments. Include
  the existing status launch. Do not include a production scene, state
  publisher, joint-state filter, controller manager/spawner, gripper, mobile
  arm, Nav2, smoke, pick, or execution client.

- [ ] **Step 2: Run focused GREEN test**

  Run the focused test and require all new contracts to pass.

- [ ] **Step 3: Run original suites for regression**

  Run vision `test_mcb_*.py`, production-line `test_*.py`, and the MoveIt config
  pytest. Require at least the original 163 and 35 tests plus all new tests.

---

### Task 5: Syntax and four-package build verification

**Files:**
- Verify the three new launch files and all changed test/config files.

**Interfaces:**
- Consumes: completed static implementation.
- Produces: installed launch/config artifacts in the container workspace.

- [ ] **Step 1: Compile launch Python**

  Run the user-specified `python3 -m py_compile` for all three new launch files.

- [ ] **Step 2: Build selected packages**

  Run `colcon build --symlink-install --packages-select
  ur5e_gripper_moveit_config production_line_bringup assembly_task_interfaces
  vision --event-handlers console_direct+`.

- [ ] **Step 3: Source fresh install and rerun all tests**

  Source `/opt/ros/humble/setup.bash` and `install/setup.bash` with nounset
  disabled only while sourcing, then rerun all relevant suites.

- [ ] **Step 4: Run `git diff --check`**

  Require zero output and exit status zero.

---

### Task 6: JointState prerequisites and online read-only acceptance

**Files:**
- Read only: installed ROS graph and parameters.
- Modify profile only if every online check succeeds: `src/production_line_bringup/config/moveit_system_profiles.yaml`.

**Interfaces:**
- Consumes: running production simulation/state publishers/controllers.
- Produces: evidence for online availability and isolation; never produces a command or goal.

- [ ] **Step 1: Validate production node prerequisites**

  Read `ros2 node list`, topic names/types, and controller-manager availability.
  If either JointState topic is absent/wrong-type, report
  `JOINT_STATE_SOURCE_UNAVAILABLE` and do not launch. Read one message from each
  topic and compare its `name` list against literal required joint sets derived
  from the SRDF/URDF. If incomplete, report `JOINT_NAMES_INCOMPLETE` and do not
  launch.

- [ ] **Step 2: Start aggregate launch without GUI**

  Start with `use_sim_time:=true allow_trajectory_execution:=false
  start_rviz:=false`. Keep the process in a managed terminal session for
  inspection and cleanup.

- [ ] **Step 3: Read isolated graph and parameters**

  Enumerate sorted nodes, actions, planning services, and planning-scene topics.
  Require both namespaced nodes and no root or split nodes. Read each node's
  parameter list, semantic XML, and `allow_trajectory_execution`; confirm the
  group sets and false execution values without planning.

- [ ] **Step 4: Read controller states and resolved interfaces**

  Use `ros2 control list_controllers -c` for the three existing controller
  managers only. Enumerate actions and require the six exact controller action
  paths with no MoveIt namespace pollution. Never switch or start controllers.

- [ ] **Step 5: Update profile only on complete success**

  If and only if both MoveIt nodes coexist and every isolation check passes,
  update the two `source_launch` values to the namespaced launches and remove
  `LEGACY_ROOT_MOVE_GROUP_NAMESPACE_CONFLICT`. Keep all execution flags false
  and mobile arm disabled. Otherwise leave the profile unchanged and report
  “未完成在线共存”.

- [ ] **Step 6: Stop only the aggregate launch started by this task**

  Send interrupt to the managed aggregate-launch process. Do not stop or alter
  any production process.

---

### Task 7: Final verification and report

**Files:**
- Read only: complete diff/status and installed runtime evidence.

**Interfaces:**
- Consumes: all test/build/runtime results.
- Produces: the required ordered final report.

- [ ] **Step 1: Invoke verification-before-completion**

  Run fresh syntax, focused tests, complete suites, build (or verify the fresh
  successful build output), and `git diff --check`; inspect `git status --short`.

- [ ] **Step 2: Audit prohibited changes and actions**

  Confirm no diff touches `outfeed_photoeye` or production `dg_mcb_2p`,
  `dg_mcb_outfeed_test` remains, and no command history from this task sent a
  planning/execution/control/navigation request.

- [ ] **Step 3: Report evidence without overclaiming**

  Report baseline 163+35, exact nodes/interfaces/parameters/controller paths,
  new and total test counts, build and diff results, status profile output,
  online success or explicit “未完成在线共存”, and confirmation of no commit or
  push.
