# MCB 3D Measurement and Geometric Grasp Candidates V1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add timestamp-aware RGB-D measurement, geometric grasp feasibility analysis, top-down and angled candidate generation, and RViz debug output without commanding any robot or gripper.

**Architecture:** Keep the existing 2D detector compatible and add an optional stamped `vision_msgs` output. Put depth conversion, point-cloud estimation, gripper analysis, and candidate generation in ROS-independent modules; a thin ROS node owns synchronization, TF, standard-message publication, and markers.

**Tech Stack:** ROS 2 Humble `rclpy`, Gazebo Classic RGB-D topics, standard ROS messages, `message_filters`, `tf2_ros`, `cv_bridge`, Python standard library, synthetic `unittest` tests.

## Global Constraints

- Do not control the arm or gripper and do not call attach/lock services.
- Do not modify robot Xacro, MoveIt configuration, conveyors, or `outfeed_photoeye`.
- Preserve `/vision/mcb/valid`, seven-field `/vision/mcb/target_2d`, and `/vision/mcb/annotated_image`.
- A candidate is a `geometric_grasp_candidate`, not a collision-free MoveIt trajectory.
- Treat visible RGB-D points as a visible-surface OBB estimate, not complete CAD reconstruction.
- Do not commit or push any changes.

---

### Task 1: Depth geometry

**Files:**
- Create: `src/vision/vision/mcb_depth_geometry.py`
- Test: `src/vision/test/test_mcb_depth_geometry.py`

**Interfaces:**
- Produces `CameraIntrinsics`, `DetectionRegion`, `depth_image_to_meters()`, `backproject_pixel()`, `mad_filter()`, `extract_camera_points()`, and rigid transform helpers.

- [ ] Write tests for 16UC1/32FC1, invalid values, MAD filtering, backprojection, mask extraction, and rigid transforms.
- [ ] Run the tests and confirm they fail because the module is absent.
- [ ] Implement per-pixel conversion and rotated/axis-aligned inner masks without reading only the center pixel.
- [ ] Run the depth tests and retain exact units in metres.

### Task 2: Visible-surface 3D estimator

**Files:**
- Create: `src/vision/vision/mcb_3d_estimator.py`
- Test: `src/vision/test/test_mcb_3d_estimator.py`

**Interfaces:**
- Consumes camera/world point lists and fixed-plane configuration.
- Produces `Measurement3D` with centre, ordered dimensions, axes, yaw, normal, distance, quality flags, and explicit invalid reason.

- [ ] Write synthetic rotated-box tests for dimensions, yaw equivalence, +Z normal, point-count failure, and Detect-orientation invalidation.
- [ ] Run and observe the missing-module failure.
- [ ] Implement robust percentile bounds, XY PCA, fixed working-plane filtering, 3D covariance normal estimation, and quality scoring.
- [ ] Run estimator tests.

### Task 3: Gripper feasibility

**Files:**
- Create: `src/vision/vision/mcb_grasp_analyzer.py`
- Test: `src/vision/test/test_mcb_grasp_analyzer.py`

**Interfaces:**
- Produces `GripperConfig`, `GraspAnalysis`, and per-axis feasibility with stable rejection codes.

- [ ] Write tests for a 36 mm side, maximum opening, safety margin, contact height, quality, ROI, TF, depth, and orientation gates.
- [ ] Run and observe failure.
- [ ] Implement short-side and long-side checks independently; prefer short side only as a score input.
- [ ] Run analyzer tests.

### Task 4: Geometric candidate generator

**Files:**
- Create: `src/vision/vision/mcb_grasp_candidate_generator.py`
- Test: `src/vision/test/test_mcb_grasp_candidate_generator.py`

**Interfaces:**
- Produces top-down and signed 20/35 degree `GraspCandidate` objects, contacts, widths, scores, pregrasp/grasp poses, and recommendation.

- [ ] Write tests for candidate types/order, long-side enablement, signed tilts, maximum tilt, contacts, width, and plane clearance.
- [ ] Run and observe failure.
- [ ] Implement orthonormal tool orientation for configurable local closing axis and approach-vector tilt.
- [ ] Run candidate tests.

### Task 5: Stamped 2D interface and ROI

**Files:**
- Modify: `src/vision/vision/mcb_vision_node.py`
- Modify: `src/vision/config/mcb_vision_v1.yaml`
- Modify: `src/vision/launch/mcb_vision_v1.launch.py`
- Modify: `src/vision/vision/mcb_geometry.py`
- Test: `src/vision/test/test_mcb_geometry.py`

**Interfaces:**
- Preserves the seven legacy fields and adds `orientation_valid`; when importable, adds `Detection2DArray` with the RGB header.

- [ ] Add failing pure tests for legacy serialization and normalized ROI/exclusion decisions.
- [ ] Implement helpers and node publications; publish empty stamped arrays on invalid frames.
- [ ] Draw pickup ROI, exclusions, and rejected centers in the annotated image.
- [ ] Run legacy tests.

### Task 6: 3D ROS node and visualization

**Files:**
- Create: `src/vision/vision/mcb_3d_grasp_node.py`
- Create: `src/vision/config/mcb_3d_grasp.yaml`
- Create: `src/vision/launch/mcb_3d_grasp.launch.py`
- Create: `src/vision/launch/mcb_vision_pipeline_v2.launch.py`
- Modify: `src/vision/package.xml`
- Modify: `src/vision/setup.py`
- Modify: `src/vision/README.md`

**Interfaces:**
- Strict mode synchronizes `Detection2DArray` and depth with ATS; legacy mode records its reception-time limitation and checks age.
- Publishes all required measurement, feasibility, recommendation, flattened metrics, PoseArray, MarkerArray, and optional PointCloud2 topics.

- [ ] Implement cached CameraInfo, timestamp checks, TF at depth stamp, and immediate invalidation with no stale pose publication.
- [ ] Implement standard-message conversion and MarkerArray centre/axes/normal/OBB/candidates/contacts/recommendation.
- [ ] Document quality and metric field order and the model/geometry limitations.
- [ ] Add launch overrides and console entry point.

### Task 7: Verification

- [ ] Run `py_compile` for every new module and launch file.
- [ ] Run all vision tests with synthetic inputs.
- [ ] Run `colcon build --symlink-install --packages-select vision --event-handlers console_direct+` in a ROS 2 Humble shell.
- [ ] Verify installed executables and topic interfaces.
- [ ] If Gazebo/ROS are running, validate safe failure with the current Detect-only cube model without claiming an MCB result.
- [ ] Run `git diff --check` and report full `git status --short`.
