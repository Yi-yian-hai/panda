# Multi-Workpiece Vision V1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and verify a deterministic, profile-driven, three-class single-target Pilot30 synthetic dataset path without changing Matrix80.

**Architecture:** Add an independent `vision.multi_workpiece_synthetic` package for planning, representation geometry, writing, ROS/Gazebo generation, checking, contact sheets, and the Pilot runner. Reuse validated Workpiece Profiles and dependency-light MCB projection/safety primitives, but do not modify frozen Matrix80 planning, writer, checker, or config.

**Tech Stack:** Python 3.10, dataclasses, PyYAML, NumPy, OpenCV, ROS 2 Humble, Gazebo Classic, pytest, colcon.

## Global Constraints

- Detector classes are exactly `0=mcb`, `1=contactor`, `2=terminal`; relay is excluded.
- Pilot Profiles are exactly `chint_nxb63_2p`, `chint_cjx2`, `chint_sak25`; the simulation surrogate is forbidden.
- Exactly 30 single-target samples: ten per class and `8 train / 1 val / 1 test` per class.
- Labels contain exactly one YOLO OBB and use `profile.class_id`.
- Schema remains v2 with additive identity, representation, provenance, truth, artifact, and seed fields.
- Output is under `/root/ros2_ws/multi_workpiece_datasets`; never under `mcb_v3_datasets`.
- Do not read or modify the formal Matrix80 dataset.
- Do not modify `mcb_synthetic/planning.py`, `dataset_writer.py`, `matrix80_check.py`, or `mcb_synthetic_matrix80.yaml`.
- Do not widen `GazeboDatasetClient` destructive names.
- Do not train/infer YOLO, implement multi-target, MoveIt, grasp, CHINT physics, or 800-image generation.

---

### Task 1: Deterministic Pilot30 Planning

**Files:**
- Create: `src/vision/vision/multi_workpiece_synthetic/__init__.py`
- Create: `src/vision/vision/multi_workpiece_synthetic/planning.py`
- Create: `src/vision/test/test_multi_workpiece_planning.py`

**Interfaces:**
- `PilotSamplePlan(sample_index, sample_id, split, workpiece_id, class_id, class_name, pose_mode, plan_seed, scene_seed, augmentation_seed)`.
- `build_pilot30_plans(root_seed: int, catalog: WorkpieceCatalog) -> tuple[PilotSamplePlan, ...]`.
- `pilot_plan_for_index(plans, index)` and `plan_to_metadata(plan)`.

- [ ] RED tests assert identical rebuilding, 30 unique IDs, class histograms `10/10/10`, split `24/3/3`, per-class `8/1/1`, exact Profile class/name/model bindings, and rejection when a Pilot ID is replaced by the surrogate or wrong class/model.
- [ ] Run `python3 -m pytest src/vision/test/test_multi_workpiece_planning.py -q`; expect import/API failure.
- [ ] GREEN uses SHA-256-derived seeds and deterministic shuffling of literal class/split rows; pose modes cycle deterministically among `upright/tilt_x/tilt_y`.
- [ ] Run focused test, full `test_workpiece_profile.py`, `git diff --check`, and commit `feat: add multi-workpiece trial planning`.

### Task 2: CAD Representation Geometry

**Files:**
- Create: `src/vision/vision/multi_workpiece_synthetic/representation_geometry.py`
- Create: `src/vision/test/test_multi_workpiece_representation_geometry.py`

**Interfaces:**
- `load_visual_representation_geometry(profile, model_root: Path) -> ModelGeometry`.
- `representation_metadata(profile, geometry) -> dict`.

- [ ] RED tests load all three real assets and assert model names, mesh URI, scale `0.001`, SDF visual pose, bottom `z≈0`, and representation sizes equal raw CAD AABB in x/y/z order.
- [ ] RED tests cover missing model, Profile/model mismatch, absent/multiple mesh visual, nonuniform/invalid scale, visual rotation, malformed STL, URI escape, and raw-AABB mismatch.
- [ ] Run test; expect missing module/API.
- [ ] GREEN parses SDF and ASCII/binary STL vertices, applies uniform scale and visual translation, constructs `ModelGeometry.from_box`, and validates Profile provenance boundaries.
- [ ] Run representation plus existing projection/model geometry tests, diff check, and commit `feat: add multi-workpiece representation geometry`.

### Task 3: Independent Multi-Workpiece Writer and Metadata

**Files:**
- Create: `src/vision/vision/multi_workpiece_synthetic/writer.py`
- Create: `src/vision/vision/multi_workpiece_synthetic/metadata.py`
- Create: `src/vision/test/test_multi_workpiece_writer.py`
- Create: `src/vision/test/test_multi_workpiece_metadata.py`

**Interfaces:**
- `PilotSamplePayload` and `MultiWorkpieceDatasetWriter.write_sample(payload)`.
- `build_pilot_metadata(plan, profile, geometry, pose_world, projection, artifact_paths) -> dict`.

- [ ] RED tests assert `mwv1_NNNNNN`, exact one-line label, class derived from Profile, three-class `data.yaml`, atomic artifacts/manifest, duplicate rejection, cleanup on commit failure, and unique IDs.
- [ ] RED metadata tests assert schema v2, broad class/product separation, Gazebo representation, world pose, semantic/raw/manufacturer dimensions, OBB, artifact paths, all seeds, and STL provenance; surrogate-as-product is rejected.
- [ ] Run tests; expect missing modules.
- [ ] GREEN implements a standalone atomic writer and metadata builder without importing the frozen MCB writer.
- [ ] Run focused tests plus MCB writer regressions, diff check, and commit `feat: add multi-workpiece synthetic writer`.

### Task 4: Generic Projection Admission and Gazebo Generator

**Files:**
- Create: `src/vision/vision/multi_workpiece_synthetic/generator_node.py`
- Create: `src/vision/test/test_multi_workpiece_generator.py`
- Modify: `src/vision/setup.py`

**Interfaces:**
- Pure helpers `validate_pilot_profile`, `sample_scene_pose`, `validate_single_target_projection`, and `serialize_single_target_label`.
- ROS executable `multi_workpiece_synthetic_generate` with `main()`.

- [ ] RED tests assert class 0/1/2 labels from Profiles, exactly one label, surrogate/invalid Gazebo model rejection, deterministic bounded poses with small tilt, out-of-view/minimum-area rejection, scene entity gate use, and existing dataset whitelist refusal for non-owned names.
- [ ] Run test; expect missing module/API.
- [ ] GREEN implements pure helpers then a ROS-lazy node using existing Robot3 synchronized capture, CameraInfo, TF, Gazebo truth, projection, the existing `dg_mcb_dataset_target`, and ownership-safe cleanup. It loads one plan index per invocation and fails closed before writer commit.
- [ ] Run generator tests, scene-gate/Gazebo-client regressions, syntax, diff check, and commit `feat: add multi-workpiece gazebo generator`.

### Task 5: Pilot Checker and Contact Sheet

**Files:**
- Create: `src/vision/vision/multi_workpiece_synthetic/checker.py`
- Create: `src/vision/vision/multi_workpiece_synthetic/contact_sheet.py`
- Create: `src/vision/test/test_multi_workpiece_checker.py`
- Create: `src/vision/test/test_multi_workpiece_contact_sheet.py`
- Modify: `src/vision/setup.py`

**Interfaces:**
- `check_pilot_dataset(root, root_seed, catalog) -> dict`.
- `write_contact_sheet(root, output_path) -> Path`.

- [ ] RED checker fixture creates a complete literal 30-record dataset and asserts counts/histograms; mutations cover duplicate IDs, missing/extra/orphan artifacts, zero/two labels, invalid/mismatched class, wrong Profile identity/seed/split, path escape, and incomplete sample.
- [ ] RED contact-sheet test asserts output exists, dimensions are nonzero, and all 30 IDs are accepted in deterministic order after a successful check.
- [ ] Run tests; expect missing modules.
- [ ] GREEN implements machine-readable summary and 5x6 annotated contact sheet with OBB and required caption.
- [ ] Run focused tests, diff check, and commit `feat: add multi-workpiece pilot checker`.

### Task 6: Pilot30 Configuration and Runner

**Files:**
- Create: `src/vision/config/multi_workpiece_vision_pilot30.yaml`
- Create: `src/vision/scripts/run_multi_workpiece_vision_pilot30.sh`
- Create: `src/vision/scripts/check_multi_workpiece_vision_pilot30.py`
- Create: `src/vision/scripts/make_multi_workpiece_contact_sheet.py`
- Create: `src/vision/test/test_multi_workpiece_pilot_config.py`
- Create: `src/vision/test/test_multi_workpiece_pilot_runner.py`

**Interfaces:**
- Config fixes root seed, Profiles, quotas/splits, Robot3 topics/frame, pose/gate/retry settings, required scene entities, and output prefix.
- Runner accepts no sample-count override, creates timestamped root, health-checks services, runs exactly indices 0..29, checks, creates contact sheet, and writes `/tmp/multi_workpiece_vision_pilot30_root.txt`.

- [ ] RED tests load config and assert every fixed contract; execute runner in dependency-check/dry fixture mode to prove 30 generator calls, no Matrix80 path, approved output base, checker/contact sheet ordering, and required Gazebo model paths.
- [ ] Run tests; expect missing files/behavior.
- [ ] GREEN adds config/scripts and setup entry points without editing Matrix80 config/scripts.
- [ ] Run focused config/runner tests, all multi-workpiece tests, MCB runner regression, diff check, and commit `feat: add three-class vision pilot profile`.

### Task 7: Generate Pilot30 and Fresh Verification

**Files:**
- Create: `docs/superpowers/verification/2026-08-07-multi-workpiece-vision-v1.md`

- [ ] Fresh syntax-check all new Python modules/scripts.
- [ ] Fresh run all `test_multi_workpiece_*.py`, full `src/vision/test`, and `test_mcb_synthetic_*.py`.
- [ ] Fresh run Matrix80 frozen diff from `c176d941...` and `git diff --check`.
- [ ] Health-check Gazebo; if absent, launch the approved production-line command with required model paths. Do not restart a healthy instance.
- [ ] Run Pilot runner once, exactly 30 images, under `/root/ros2_ws/multi_workpiece_datasets`; do not access the Matrix80 dataset.
- [ ] Fresh run checker and contact sheet, record root in `/tmp/multi_workpiece_vision_pilot30_root.txt`, and visually inspect the contact sheet.
- [ ] Fresh build `assembly_task_interfaces vision` in dependency order.
- [ ] Write verification record with HEAD/commits/seed/root/counts/histograms/tests/build/invariants/contact sheet/limitations and explicit non-goals.
- [ ] Commit `docs: verify multi-workpiece vision pilot`, then run final log/diff/status evidence.
