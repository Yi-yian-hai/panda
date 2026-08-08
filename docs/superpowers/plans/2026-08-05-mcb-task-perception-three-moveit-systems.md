# MCB Task Perception and Three MoveIt Systems Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Connect the smoke MCB OBB model to the existing safe V2 RGB-D chain, add truth evaluation and robot-neutral task messages, and describe exactly three non-executing MoveIt system profiles.

**Architecture:** Existing YOLO and RGB-D nodes remain the only perception producers. A bridge translates timestamp-consistent V2 outputs into robot-neutral messages, while a separate evaluator compares observations with Gazebo truth. MoveIt configuration is read-only metadata: Robot1 is standalone, Robot2 and Robot3 share one joint MoveIt system, and the disabled mobile arm is a separate future system.

**Tech Stack:** ROS 2 Humble, Python 3, `ament_cmake`, `rosidl`, `rclpy`, `tf2_ros`, Gazebo Classic, Ultralytics OBB, `unittest`, YAML.

## Global Constraints

- Do not commit or push.
- Do not control any arm, gripper, or mobile base.
- Do not create MoveIt, trajectory, gripper, or Nav2 action clients.
- Do not modify `outfeed_photoeye`, production `dg_mcb_2p`, or delete `dg_mcb_outfeed_test`.
- Keep the existing V1/V2 topics and all existing synthetic modules compatible.
- Never promote an OBB detection directly to a valid 3D measurement; depth, TF, cloud quality, and geometry checks remain mandatory.
- Every `execution_enabled` value is `false`.
- Robot2 and Robot3 share `robot2_robot3_joint_moveit`; they never receive independent MoveIt systems or adapters.

---

### Task 1: Phase 6A validation artifact consistency

**Files:**
- Modify: `src/vision/vision/mcb_synthetic/validate_cli.py`
- Test: `src/vision/test/test_mcb_obb_training_tools.py`

**Interfaces:**
- Produces: `_validation_call_kwargs(data_path, device, output) -> dict`

- [x] Write a failing test asserting `exist_ok=True`, the requested project, and the requested run name.
- [x] Run the focused test and observe the missing helper failure.
- [x] Route `model.val()` through the helper so Ultralytics and custom outputs share one directory.
- [x] Run the focused test and `git diff --check`.

### Task 2: Discover the real three-system MoveIt topology

**Files:**
- Read: all SRDF/Xacro, MoveIt launch, controller YAML, running node parameters, and TF frames
- Create later from evidence: `src/production_line_bringup/config/moveit_system_profiles.yaml`

**Interfaces:**
- Produces: exact system namespace, move_group name, description parameter names, planning groups, base/tool frames, controller managers, and controllers.

- [ ] Enumerate SRDF, launch, and controller configuration files.
- [ ] Extract Robot1's standalone planning group and description namespace.
- [ ] Extract the Robot2/Robot3 single-arm and dual-arm groups from the joint SRDF.
- [ ] Verify online node/parameter/controller names without sending goals.
- [ ] Mark genuinely absent values unresolved instead of guessing.

### Task 3: Phase 6B online OBB/V2 compatibility

**Files:**
- Modify only if a failing regression proves it necessary: `src/vision/vision/mcb_vision_node.py`
- Test: existing detection backend and vision node tests

**Interfaces:**
- Consumes: smoke OBB model and existing camera/depth/TF topics.
- Produces: unchanged `/vision/mcb/*` topics with Humble `bbox.center.position` and genuine OBB theta.

- [ ] Record the current Detect/cube safety state before replacing only the visual launch process.
- [ ] Start V2 with the smoke OBB model and `target_class_name=mcb` at the existing default threshold.
- [ ] Verify node/topic existence and inspect detection, orientation, measurement, and grasp state.
- [ ] Do not lower online confidence or bypass safety checks if the smoke model misses.
- [ ] Restore or separately verify the Detect/cube orientation-invalid regression.

### Task 4: Truth metric core and evaluator

**Files:**
- Create: `src/vision/vision/mcb_synthetic/truth_evaluator.py`
- Create: `src/vision/vision/mcb_synthetic/truth_evaluator_node.py`
- Create: `src/vision/launch/mcb_obb_online_evaluation.launch.py`
- Test: `src/vision/test/test_mcb_synthetic_truth_evaluator.py`

**Interfaces:**
- Produces: `evaluate_truth_sample(truth, estimate) -> dict` and append-only `v2_vs_truth.csv` rows.
- Missing detections/invalid measurements produce empty error fields, never numeric zero.

- [ ] Write failing pure tests for center, distance, dimensions, pi-equivalent yaw, normal angle, and missing estimates.
- [ ] Run the focused tests and observe missing API failures.
- [ ] Implement finite-value vector and angle metrics independent of ROS.
- [ ] Implement a read-only ROS node that synchronizes truth/estimate identity and writes CSV.
- [ ] Run focused tests and `git diff --check`.

### Task 5: Robot-neutral task interface package

**Files:**
- Create: `src/assembly_task_interfaces/package.xml`
- Create: `src/assembly_task_interfaces/CMakeLists.txt`
- Create: `src/assembly_task_interfaces/msg/ObjectObservation.msg`
- Create: `src/assembly_task_interfaces/msg/GraspCandidate.msg`
- Create: `src/assembly_task_interfaces/msg/GraspCandidateArray.msg`
- Create: `src/assembly_task_interfaces/msg/MoveItSystemStatus.msg`
- Test: `src/vision/test/test_mcb_task_interfaces_schema.py`

**Interfaces:**
- Produces: four ROS messages with header-owned frame semantics and no robot-specific execution fields.

- [ ] Write failing schema tests for required fields, fixed contact point count, package dependencies, and execution status.
- [ ] Run tests and observe missing package failures.
- [ ] Add the minimal `ament_cmake`/`rosidl_default_generators` package.
- [ ] Build the interface package and inspect all four messages with `ros2 interface show`.

### Task 6: Timestamp-safe MCB task bridge

**Files:**
- Create: `src/vision/vision/mcb_task_bridge.py`
- Create: `src/vision/vision/mcb_task_bridge_node.py`
- Create: `src/vision/config/mcb_task_bridge.yaml`
- Create: `src/vision/launch/mcb_task_bridge.launch.py`
- Modify: `src/vision/setup.py`, `src/vision/package.xml`
- Test: `src/vision/test/test_mcb_task_bridge.py`

**Interfaces:**
- Produces: `/task_perception/object_observations` and `/task_perception/grasp_candidates`.
- All input and output topics are ROS parameters/remappable names; PoseStamped/PoseArray headers anchor time and frame.

- [ ] Write failing pure tests for stamp inheritance, unit axes, stale/TF invalidation, empty invalid candidates, and false IK/collision flags.
- [ ] Add static tests proving no control/action client imports and no fixed Robot3 MoveIt dependency.
- [ ] Implement immutable snapshot conversion helpers.
- [ ] Implement the ROS orchestration node using cached inputs only when stamps/frames match the configured tolerance.
- [ ] Add launch/config/install metadata and run focused tests.

### Task 7: Three MoveIt system profile validator

**Files:**
- Create: `src/production_line_bringup/config/moveit_system_profiles.yaml`
- Create: `src/production_line_bringup/production_line_bringup/moveit_system_profiles.py` or the package's actual Python module location
- Test: `src/production_line_bringup/test/test_moveit_system_profiles.py`

**Interfaces:**
- Produces: `load_moveit_system_profiles(path) -> dict` and `validate_moveit_system_profiles(data) -> tuple[str, ...]`.

- [ ] Write failing tests for exactly three systems and all 21 structural constraints.
- [ ] Populate YAML exclusively from Task 2 evidence, leaving no guessed enabled-system values.
- [ ] Validate Robot2 and Robot3 share one joint system but have distinct controller managers.
- [ ] Validate mobile MoveIt and navigation remain disabled and all execution flags are false.
- [ ] Run package tests and `git diff --check`.

### Task 8: Read-only MoveIt system status publisher

**Files:**
- Create: `src/production_line_bringup/production_line_bringup/moveit_system_status.py`
- Create: `src/production_line_bringup/production_line_bringup/moveit_system_status_node.py`
- Create: `src/production_line_bringup/config/moveit_system_status.yaml`
- Create: `src/production_line_bringup/launch/moveit_system_status.launch.py`
- Modify package entry points/build metadata as required by the existing package type
- Test: `src/production_line_bringup/test/test_moveit_system_status.py`

**Interfaces:**
- Produces: `/task_coordination/moveit_system_status` with exactly three system IDs.
- Only graph/parameter reads are permitted; disabled mobile status includes `DISABLED_PROFILE`.

- [ ] Write failing status derivation and source-safety tests.
- [ ] Implement pure status derivation from profile plus graph/parameter availability booleans.
- [ ] Implement a timer publisher that performs only ROS graph and parameter reads.
- [ ] Confirm source contains no MoveIt/action/controller/Nav2 clients.

### Task 9: Full verification and read-only online acceptance

**Files:**
- Modify documentation only if actual interfaces differ from prior README claims.

**Interfaces:**
- Verifies all new executables, messages, profiles, V2 topics, generic topics, truth CSV, and three-system status output.

- [ ] Run `py_compile` on all new Python and launch files.
- [ ] Run every `test_mcb_*.py` plus production bringup profile/status tests.
- [ ] Build `assembly_task_interfaces`, `vision`, `production_line_bringup`, and `conveyor_belt_sim`.
- [ ] Inspect the four message types and executable lists.
- [ ] Run V2, bridge, evaluator, and status nodes without duplicate scene/camera processes.
- [ ] Record actual invalid/missing online results verbatim; never fabricate errors for missed detections.
- [ ] Run `git diff --check` and capture complete `git status --short`.
