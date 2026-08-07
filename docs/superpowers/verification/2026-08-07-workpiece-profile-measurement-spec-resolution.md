# Workpiece Profile, Measurement, and Spec Resolution Phase 1 Verification

Verification time: 2026-08-07T07:00:01Z (UTC)

## Design Coverage

- Profile/Catalog: immutable validated dataclasses, duplicate-ID/class-map rejection, unique-key YAML loading.
- Identity: `dg_mcb_2p_dataset_static` and `chint_nxb63_2p` remain independent identities.
- Roles: the legacy dataset model is `simulation_surrogate` and ineligible; all three CHINT entries are eligible `physical_product` profiles.
- Geometry provenance: raw STL AABB, semantic dimensions/axes, and absent manufacturer nominal dimensions remain separate fields.
- Depth: `16UC1` mm conversion, `32FC1` metre copy, OBB mask erosion, finite/range/zero filtering, valid fraction, median/MAD outlier rejection, and retained-fraction gates are covered.
- Measurement: pinhole backprojection uses `fx/fy/cx/cy`; distance is median Euclidean camera range; planar extents use backprojected points and a fitted visible plane; `height_m` always remains `None`.
- Resolver: only eligible physical products are considered; unique, ambiguous, and no-match outcomes, class filtering, inclusive tolerance, and surrogate exclusion are covered.
- Metadata: schema version remains 2; Profile fields are additive and legacy fields remain unchanged.
- Generator: positive Matrix80 samples are fixed to the validated legacy surrogate; class ID remains 0. Hard negatives receive no false workpiece identity.
- Matrix80 and safety: frozen planning/writer/checker/config files are unchanged; scene entity and Gazebo safety tests pass.
- Phase 2 exclusions are preserved. No MoveIt execution, multi-target generator, inference node, CHINT physics, OCR, lighting expansion, recovery daemon, mobile arm, or dataset generation was added.

## Fresh Verification Results

All commands below completed with exit code 0.

- Python syntax: four production modules compiled with no output.
- Focused new-feature tests: `43 passed in 0.15s`.
- `assembly_task_interfaces` schema tests: `5 passed in 0.00s`.
- Complete MCB synthetic tests: `158 passed in 1.14s`.
- Complete vision tests: `336 passed in 2.61s`.
- Matrix80 frozen-file diff against `a92f6a67...`: no output.
- `git diff --check a92f6a67.....HEAD`: no output.
- Pre-record `git status -sb`: clean `feature/mcb-v3-mixed-dataset-generator`.
- ROS build: `assembly_task_interfaces` finished first, then `vision`; `2 packages finished [6.05s]`, no warnings reported.

No command read, modified, repaired, or generated `/root/ros2_ws/mcb_v3_datasets/mcb_obb_synth_v3_matrix80_20260806_221112`. No Gazebo batch generation was run.

## Legacy Perception / MoveIt Compatibility

The restored `assembly_task_interfaces` source is the byte-identical source previously built successfully in the main workspace. Its absence was an omitted untracked source-package baseline, not an obsolete dependency. It preserves these contracts without Phase 1 ROS schema changes:

- `ObjectObservation`: perception identity, pose, dimensions, long/short axes, distance, and measurement quality.
- `GraspCandidate`: non-executing pregrasp/grasp/retreat geometry, required opening, feasibility, IK/collision check flags.
- `GraspCandidateArray`: multiple candidates for one observed object.
- `MoveItSystemStatus`: logical MoveIt system membership, planning groups, availability, and execution state.

The existing `mcb_task_bridge` remains a perception/task-interface bridge: Phase 1 Profile, RGB-D measurement, and resolver code does not depend on MoveIt or issue trajectories.

The historical Robot3 chain exists (`right_ur_manipulator` pregrasp, descent, gripper close, Gazebo `lock_robot3_mcb`, lift). Existing geometry code independently evaluates long-side and short-side grasp feasibility and generates only feasible candidates. The audited pick code does not add an MCB `CollisionObject` to the MoveIt PlanningScene and does not use `AttachedCollisionObject`, `attachObject`, or `attachCollisionObject`; the Gazebo lock service is a distinct mechanism.

Robot2 and Robot3 share one combined MoveIt robot model/SRDF/planning scene with `left_ur_manipulator`, `right_ur_manipulator`, and `dual_arm`. Their controller managers and arm/gripper controllers remain independently namespaced under `/robot2` and `/robot3`. Historical launches still create a root `/move_group`; namespace isolation from Robot1 remains future integration work.

Robot1 remains an independent MoveIt system using `ur_manipulator` (`base_link` to `tool0`) and `/robot1/controller_manager`. The future mobile-arm MoveIt system remains independent and disabled, with navigation also disabled. Phase 1 changes none of these systems.

## Collision Layer Audit

1. Gazebo physical collision: `dg_mcb_2p` is dynamic and has a `0.036 x 0.070 x 0.082 m` box collision, mass `0.22 kg`, explicit inertia, friction `mu=mu2=1.8`, and ODE contact parameters. The dataset-static model preserves those values and visuals but is static.
2. Robot URDF/SRDF collision: robot and gripper collision geometry is part of their MoveIt robot representation and is independent of workpiece SDF collision.
3. PlanningScene workpiece/environment collision: no audited evidence showed the historical MCB being added or attached. Gazebo collision therefore does not imply a MoveIt `CollisionObject`.

`dg_real_chint_nxb63_2p` remains a static CAD-backed visual mesh with no collision or inertial qualification. This describes the digital asset only, not the real product's physical properties.

## Future Physical Workpiece / MoveIt Integration

Physical Workpiece + Grasp Qualification remains a separate phase: physical identity-to-representation mapping; datasheet/CAD qualification; simplified Gazebo collision; mass, inertia, friction/contact; allowed/forbidden grasp faces; opening and approach constraints; Robot2/Robot3 ownership; shared PlanningScene `CollisionObject`; post-grasp `AttachedCollisionObject`; `dual_arm` coordination; migration of the legacy MCB analyzer/candidate generator; and rigorous re-diagnosis of long-side grasp failure.

All three CHINT CAD-backed assets (`dg_real_chint_nxb63_2p`, `dg_real_chint_cjx2`, `dg_real_chint_sak25`) still lack qualified collision, mass, inertia, and contact properties. Mobile-arm reuse and Nav2 integration also remain future work.
