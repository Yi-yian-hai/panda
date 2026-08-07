# Multi-Workpiece Vision V1 Design

## Goal and Fixed Scope

Build a profile-driven, single-target synthetic vision path for a 30-image engineering Pilot. Detector classes are fixed to `0=mcb`, `1=contactor`, and `2=terminal`. The Pilot contains ten images per class and exactly `8 train / 1 val / 1 test` per class. It generates YOLO OBB labels, RGB, depth, metadata, a manifest, a machine-readable checker summary, and a 30-tile annotated contact sheet.

This path is independent of the frozen Matrix80 path. It does not train or run YOLO, execute MoveIt, qualify CHINT physics, implement multi-target scenes, or generate an 800-image dataset.

## Audited Asset Contract

The Catalog and Gazebo assets agree exactly:

| Workpiece profile | Class | Gazebo model | Role |
|---|---:|---|---|
| `chint_nxb63_2p` | `0 / mcb` | `dg_real_chint_nxb63_2p` | `physical_product` |
| `chint_cjx2` | `1 / contactor` | `dg_real_chint_cjx2` | `physical_product` |
| `chint_sak25` | `2 / terminal` | `dg_real_chint_sak25` | `physical_product` |

Each SDF contains one `real_cad_visual`, references `model://<gazebo-model>/meshes/model.stl`, and uses scale `0.001 0.001 0.001`. Its visual pose translates the STL AABB into model-local coordinates with the bottom near local `z=0`. Representation geometry is therefore computed from the STL vertex AABB, mesh scale, and SDF visual pose. Semantic product dimensions and their axis mapping remain separate metadata; they are not substituted for representation axes during projection.

`dg_mcb_2p_dataset_static` remains class 0, `simulation_surrogate`, and resolver-ineligible, but it is not a Pilot target. Matrix80 continues to bind it independently.

## Selected Architecture

Three approaches were evaluated:

1. **Selected: an independent `vision.multi_workpiece_synthetic` package.** It reuses `WorkpieceCatalog`, dependency-light projection/types, label serialization, camera capture concepts, and the existing dataset-only Gazebo entity name. It owns new planning, representation geometry, writer, generator, checker, contact sheet, configuration, and runner modules. This isolates the Pilot from Matrix80 frozen contracts.
2. Modify the MCB Matrix80 planning/writer/checker to become generic. Rejected because those files are frozen and their sample IDs, manifest, and class schema are validated baselines.
3. Copy one generator per class. Rejected because it duplicates safety, camera, projection, metadata, and retry behavior and blocks future multi-workpiece evolution.

Data flow:

```text
workpiece_catalog.yaml
  -> validated physical-product Pilot bindings
  -> deterministic 30-slot plan
  -> SDF/STL representation geometry
  -> dataset-owned Gazebo target + deterministic pose
  -> Robot3 synchronized RGB/depth/CameraInfo + TF + Gazebo pose truth
  -> representation AABB projection and full-image gate
  -> exactly one Profile-derived YOLO OBB label
  -> atomic Pilot writer + manifest
  -> Pilot checker
  -> annotated contact_sheet.png
```

## Deterministic Planning

`build_pilot30_plans(root_seed)` returns 30 immutable plans. Each class has literal split slots `train` eight times, then `val`, then `test`; class/split rows are deterministically shuffled using SHA-256-derived namespaces. Each plan records `sample_index`, `sample_id`, `split`, `workpiece_id`, `class_id`, `class_name`, `pose_mode`, `plan_seed`, `scene_seed`, and `augmentation_seed`.

Sample IDs use `mwv1_000000` through `mwv1_000029`. The same root seed produces byte-for-byte equal plans. Class IDs and names are copied only from validated Profiles; plan construction rejects substitutions, surrogate targets, mismatched model names, duplicate class mappings, and any quota other than the fixed Pilot contract.

Pose modes are `upright`, `tilt_x`, and `tilt_y`. Scene seed deterministically selects bounded XY offsets, full yaw variation, and small roll/pitch variations. The representation AABB and existing plane-safe calculation keep all corners above the working plane. Projection must be fully inside the Robot3 image and exceed the configured minimum area; otherwise the attempt fails closed and no sample is committed.

## Representation Geometry

The geometry loader accepts only the audited Phase V1 visual form: one mesh visual, finite six-value pose with zero visual rotation, uniform positive mesh scale, a local `model://` URI matching the Profile model, and ASCII or binary STL vertices. It creates `ModelGeometry` from transformed vertex AABB bounds and validates its size against `profile.geometry.raw_cad_bbox_m` in raw x/y/z order. Missing/mismatched models, URI escapes, malformed meshes, multiple target visuals, nonzero visual rotation, or geometry mismatch fail closed.

The semantic metadata retains all four Phase 1 concepts: `raw_cad_bbox_m`, `semantic_dimensions_m`, `semantic_axis_mapping`, and nullable `manufacturer_nominal_dimensions_m`. `chint_sak25` remains only a CAD-backed terminal visual identity; no new electrical or DIN-rail claims are added.

## Writer and Dataset Contract

The new writer is independent of `mcb_synthetic.dataset_writer`. It accepts only `mwv1_NNNNNN`, `train|val|test`, nonempty RGB/depth/preview bytes, one valid YOLO OBB line, and schema-v2 JSON-safe metadata. It writes atomically under:

```text
images/{split}/{sample_id}.png
labels/{split}/{sample_id}.txt
depth/{split}/{sample_id}.npy
metadata/{split}/{sample_id}.json
previews/{sample_id}.png
manifests/samples.jsonl
data.yaml
```

`data.yaml` maps only `0:mcb`, `1:contactor`, `2:terminal`. The manifest is the commit point and includes artifact-relative paths plus plan identity. Existing files or duplicate sample IDs fail closed; partial writes are removed before a failed commit.

Each metadata document remains schema v2 and includes sample/split/class/product identity, Gazebo representation, role, Profile provenance and all geometry concepts, world truth pose, ground-truth OBB, RGB/depth/label artifact paths, and plan/scene/augmentation seeds. CAD-derived values are never placed in `manufacturer_nominal_dimensions_m`.

## Gazebo Generator and Safety

The generator uses the existing Robot3 RGB-D topics and optical frame. It loads the Catalog and Pilot plan, resolves the exact SDF through the `conveyor_belt_sim` share directory, validates representation geometry, and spawns the selected XML using the existing dataset target entity `dg_mcb_dataset_target`.

The generator uses `GazeboDatasetClient` ownership tracking and `require_dataset_entity_name()` for every delete/cleanup. It does not add any entity name or widen the whitelist. Required scene entity validation remains active. Only the currently owned dataset target is deleted; production-line entities are never cleanup candidates.

Per sample, the generator spawns or replaces one target, applies deterministic pose, waits for scene-stable synchronized RGB/depth, reads CameraInfo/TF/Gazebo truth, projects the representation AABB, validates full visibility, serializes one OBB using `profile.class_id`, writes the sample, and removes the owned target. Retry exhaustion records a rejection and stops rather than committing an unreliable sample.

The Pilot runner creates a timestamped root under `/root/ros2_ws/multi_workpiece_datasets/multi_workpiece_vision_pilot30_<timestamp>`, runs exactly the 30 planned indices, invokes the checker and contact-sheet tool, and writes the final absolute root to `/tmp/multi_workpiece_vision_pilot30_root.txt`. It health-checks ROS/Gazebo services before deciding whether the documented production-line launch is required and does not restart a healthy Gazebo instance.

## Checker and Contact Sheet

The checker requires exactly 30 unique manifest/sample IDs; class counts 10/10/10; split counts 24/3/3; per-class splits 8/1/1; and exactly 30 image, label, depth, and metadata artifacts. Every label must contain exactly one parseable OBB with class ID 0, 1, or 2 matching metadata and plan. Every artifact path must remain under the dataset root and exist. Metadata identity, representation, seeds, and split must equal the deterministic plan. Any orphan, missing, incomplete, duplicate, or extra artifact is an error.

The checker emits JSON with `ok`, errors, record count, class/split/per-class histograms, and artifact counts. The contact sheet is generated only after a successful check. It shows all 30 samples in index order with their OBB plus index, class name, workpiece ID, and split.

## Testing and Failure Boundaries

TDD covers deterministic planning, literal quotas and splits, class/Profile binding, surrogate rejection, invalid model/SDF/STL failures, visual-pose geometry, exactly-one Profile-derived label, metadata/provenance separation, writer atomicity, checker success and corruption cases, out-of-view rejection, safety whitelist preservation, runner contract, and contact-sheet tile count.

Fresh completion verification includes syntax checks, all new tests, the full vision suite, all MCB synthetic tests, the assembly/vision colcon build, Pilot generation, checker, contact sheet, Matrix80 frozen-file diff from `c176d941...`, `git diff --check`, and clean status.

## Explicit Non-Goals

V2 multi-target images, multiple instances, label association, YOLO training/inference, MoveIt and PlanningScene integration, grasp execution, CHINT collision/mass/inertia/friction, grasp Profile generalization, mobile arm/Nav2, advanced lighting, Gazebo automatic recovery, OCR, fine-grained SKU classification, and any 800-image generation are excluded.
