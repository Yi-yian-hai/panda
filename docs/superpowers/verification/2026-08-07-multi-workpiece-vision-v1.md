# Multi-Workpiece Vision V1 Verification

Date: 2026-08-07 UTC

## Revision

- Branch: feature/multi-workpiece-vision
- Verified implementation HEAD: 4ffe5fff651c0f23d70d56aba5189cdcf1b5dc97
- Task 1: 69254a5 — add multi-workpiece trial planning
- Task 2: 0d424bd — add multi-workpiece representation geometry
- Task 3: a096f6c — add multi-workpiece synthetic writer
- Task 4: bc7c3ce — add multi-workpiece gazebo generator
- Task 5: 0b89de9 — add multi-workpiece pilot checker
- Task 6: e027e2d — add three-class vision pilot profile
- Deterministic retry: 2b4e82c
- Retry cleanup stabilization: 01bbedf
- Serialized OBB checker tolerance: 4ffe5ff

## Deterministic Retry Contract

- maximum_sample_retries=10 means ten total attempts, numbered 0..9; it does not mean one initial attempt plus ten retries.
- Attempt 0 uses the unchanged plan.scene_seed.
- Later pose attempts use attempt_seed = plan.scene_seed + attempt_index * 1000003.
- Retry changes only pose sampling. Root, plan, scene, and augmentation seeds plus sample ID, split, class, and workpiece identity remain unchanged.
- Only PoseAdmissionError conditions such as TARGET_PROJECTION_TOO_SMALL and TARGET_OUT_OF_VIEW resample a pose.
- Scene, camera, Profile/model binding, and destructive-safety failures remain fatal.
- Every attempt runs dataset-owned cleanup in finally. Before reusing the target name after an admission rejection, ten consecutive read-only absence checks are required.
- Admission gates run before image encoding and the writer commit, so rejected attempts create no formal sample artifacts or manifest records.
- The formal minimum projected area remained 400 px²; pose bounds were not changed.

## Pilot Roots

Failed roots were retained as evidence and were not selected by the root pointer:

- /root/ros2_ws/multi_workpiece_datasets/multi_workpiece_vision_pilot30_20260807T091210Z — 2 committed samples; original index-2 admission failure before retry.
- /root/ros2_ws/multi_workpiece_datasets/multi_workpiece_vision_pilot30_20260807T094634Z — 2 committed samples; fatal Gazebo state failure after the first retry rejection.
- /root/ros2_ws/multi_workpiece_datasets/multi_workpiece_vision_pilot30_20260807T102814Z — 11 committed samples; exposed same-name delete/respawn lifecycle instability.
- /root/ros2_ws/multi_workpiece_datasets/multi_workpiece_vision_pilot30_20260807T103849Z — 30 committed samples; runner stopped at the old exact-float OBB checker comparison.

Successful root:

/root/ros2_ws/multi_workpiece_datasets/multi_workpiece_vision_pilot30_20260807T105346Z

/tmp/multi_workpiece_vision_pilot30_root.txt contains that exact absolute path. The runner command record contains generator indices 0..29, then checker, then contact sheet.

## Dataset Acceptance

- Root seed: 20260807
- Manifest/sample count: 30
- Class histogram: 0/mcb=10, 1/contactor=10, 2/terminal=10
- Split histogram: train=24, val=3, test=3
- Per-class split: each class has train=8, val=1, test=1
- Artifact counts: images 30, labels 30, depth 30, metadata 30, previews 30
- All 30 label files contain exactly one non-empty YOLO OBB line.
- Incomplete/orphan/duplicate sample count: 0
- Checker: valid=true; normalized error list [] (the fail-closed checker returned without exception)
- Contact sheet: /root/ros2_ws/multi_workpiece_datasets/multi_workpiece_vision_pilot30_20260807T105346Z/contact_sheet.png (1.5 MiB)

Actual retries in the successful run:

- mwv1_000002, chint_sak25: attempt 1 rejected with TARGET_PROJECTION_TOO_SMALL; attempt 2 accepted. Final projected area 459.9904811908339 px²; final position [-1.1355654163167623, -0.8305390187221974, 0.7436049050964745], pitch 0.07825349420720201, yaw 2.2865900449067142.
- mwv1_000011, chint_sak25: attempts 1–3 rejected with TARGET_PROJECTION_TOO_SMALL; attempt 4 accepted. Final projected area 524.9615130776538 px²; final position [-1.1715243101543198, -0.8292481600301588, 0.742], roll/pitch 0.0, yaw 2.4164064262472023.
- The other 28 samples passed on attempt 1.

## Fresh Verification Evidence

- Focused retry/runner tests: 14 passed
- All test_multi_workpiece_*.py: 43 passed
- All test_mcb_synthetic_*.py: 158 passed
- Full src/vision/test: 379 passed
- Python syntax: all vision.multi_workpiece_synthetic modules passed py_compile
- Shell syntax: Pilot30 runner passed bash -n
- Build: assembly_task_interfaces and vision both finished successfully with --symlink-install
- Gazebo health: all four required entity services were present; all five required production-line entities existed
- Robot3 health: fresh RGB, depth, and CameraInfo messages were received
- Matrix80 frozen diff from c176d941e93e27bb1be9376bd19df812d3f20dd8: no output
- git diff --check: passed

## Acceptance and Non-Goals

- Machine acceptance: **PASS**
- Human visual acceptance: **PASS**

Human visual review was completed on the Pilot30 contact sheet and enlarged representative samples.

The three broad workpiece classes were visually confirmed:
- MCB
- Contactor
- Terminal

The reviewed samples showed acceptable target visibility and YOLO OBB alignment, including small terminal targets and several harder near-robot/partially occluded cases.

Known limitation: Gazebo physical lighting randomization was not active because `/gazebo/set_light_properties` was unavailable. This Pilot therefore validates labeling and synthetic-data integrity under the current scene lighting, not lighting diversity.

No YOLO training or inference was run. No multi-target V2, MoveIt, Physical/Grasp Qualification, CHINT physics qualification, or 800-image dataset was implemented or executed. The formal Matrix80 dataset and its frozen implementation files were not modified.
