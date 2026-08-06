# MCB V3 Mixed Synthetic Dataset Generator Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Extend the ROS 2 Humble MCB generator so one deterministic pipeline produces exact positive and hard-negative YOLO-OBB quotas with named poses, depth-confirmed extreme occlusion, reproducible RGB augmentation, atomic persistence, and auditable trial datasets.

**Architecture:** Add pure-Python modules for immutable planning, depth visibility, RGB augmentation, and distractor catalogs. Keep ROS/Gazebo I/O in `generator_node.py`; it consumes a `SamplePlan`, dispatches to one explicit scene handler, and writes through the existing manifest-as-commit writer. Preserve synchronized post-change frame admission and safe ROS shutdown.

**Tech Stack:** Python 3.10, ROS 2 Humble, Gazebo Classic, `rclpy`, `gazebo_msgs`, OpenCV, NumPy, Python `unittest`, `colcon`, YOLO-OBB labels.

## Global Constraints

- Workspace: `/root/ros2_ws/ur5e_grasp_ws`.
- Package: `vision`.
- Use `python3 -m unittest -v`; do not introduce pytest.
- For ROS/Gazebo work, run `deactivate 2>/dev/null || true`.
- Preserve `RosSynchronizedCapture`, frame discard after scene changes, empty-frame protection, cleanup in `finally`, and `shutdown_rclpy_if_ok`.
- Exact 800-sample trial quota: train 640, val 80, test 80.
- Exact positives: upright 420, sideways 150, inverted 30.
- Exact hard negatives: empty scene 80, industrial clutter 60, similar object 40, extreme occlusion 20.
- Similar-object split: 20 generated geometry and 20 fixed-whitelist industrial models.
- Extreme occlusion requires at least 2 occluders, geometric coverage `>= 0.90`, baseline valid-depth fraction `>= 0.60`, measured visible fraction `< 0.15`, and depth tolerance `0.008 m`.
- Positive labels must contain one valid YOLO-OBB row. Hard-negative labels must be zero bytes.
- `random_seed + sample_index` fixes split and semantic category. Retry seeds may change geometry details but must not change that plan.
- RGB augmentation must preserve shape, dtype, OBB coordinates, and depth values.
- Every task follows red-green-refactor and ends with a focused commit.
- At execution time, create an isolated worktree with `superpowers:using-git-worktrees`.

---

## File Map

**Create**
- `src/vision/vision/mcb_synthetic/planning.py` — immutable exact-quota plans.
- `src/vision/vision/mcb_synthetic/visibility.py` — polygon masks and depth visibility.
- `src/vision/vision/mcb_synthetic/augmentation.py` — deterministic RGB transforms.
- `src/vision/vision/mcb_synthetic/distractors.py` — generated boxes and fixed industrial catalog.
- `src/vision/vision/mcb_synthetic/audit.py` — V3 dataset audit functions.
- `src/vision/test/test_mcb_synthetic_planning.py`
- `src/vision/test/test_mcb_synthetic_pose_modes.py`
- `src/vision/test/test_mcb_synthetic_writer_v3.py`
- `src/vision/test/test_mcb_synthetic_visibility.py`
- `src/vision/test/test_mcb_synthetic_augmentation.py`
- `src/vision/test/test_mcb_synthetic_distractors.py`
- `src/vision/test/test_mcb_synthetic_dispatch.py`
- `src/vision/test/test_mcb_synthetic_audit_v3.py`

**Modify**
- `src/vision/vision/mcb_synthetic/sampling.py`
- `src/vision/vision/mcb_synthetic/writer.py`
- `src/vision/vision/mcb_synthetic/randomization.py`
- `src/vision/vision/mcb_synthetic/generator_node.py`
- `src/vision/config/mcb_synthetic_dataset.yaml`
- `src/vision/launch/mcb_synthetic_dataset.launch.py`
- existing `mcb_dataset_audit` entry-point module

---

### Task 1: Exact Deterministic Planning

**Files**
- Create: `src/vision/vision/mcb_synthetic/planning.py`
- Test: `src/vision/test/test_mcb_synthetic_planning.py`

**Interfaces**
- `SamplePlan`
- `build_trial_plans(random_seed: int) -> tuple[SamplePlan, ...]`
- `plan_for_index(plans, sample_index: int) -> SamplePlan`
- `plan_to_metadata(plan: SamplePlan) -> dict`

- [ ] **Step 1: Write the failing test**

```python
#!/usr/bin/env python3
from collections import Counter
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.planning import build_trial_plans, plan_for_index


class TestPlanning(unittest.TestCase):
    def test_exact_quotas(self):
        plans = build_trial_plans(20260805)
        self.assertEqual(len(plans), 800)
        self.assertEqual(Counter(p.split for p in plans),
                         {"train": 640, "val": 80, "test": 80})
        self.assertEqual(Counter(p.sample_kind for p in plans),
                         {"positive": 600, "hard_negative": 200})
        self.assertEqual(
            Counter(p.pose_mode for p in plans if p.sample_kind == "positive"),
            {"upright": 420, "sideways": 150, "inverted": 30},
        )
        self.assertEqual(
            Counter(p.negative_kind for p in plans
                    if p.sample_kind == "hard_negative"),
            {
                "empty_scene": 80,
                "industrial_clutter": 60,
                "similar_object": 40,
                "extreme_occlusion": 20,
            },
        )

    def test_same_seed_is_identical(self):
        self.assertEqual(build_trial_plans(7), build_trial_plans(7))

    def test_different_seed_changes_order_not_counts(self):
        first = build_trial_plans(7)
        second = build_trial_plans(8)
        self.assertNotEqual(first, second)
        key = lambda p: (p.split, p.sample_kind, p.pose_mode, p.negative_kind)
        self.assertEqual(Counter(map(key, first)), Counter(map(key, second)))

    def test_plan_lookup_is_index_stable(self):
        plans = build_trial_plans(7)
        self.assertEqual(plan_for_index(plans, 37), plans[37])
        with self.assertRaises(IndexError):
            plan_for_index(plans, 800)


if __name__ == "__main__":
    unittest.main()
```

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_planning.py
```

Expected: `ModuleNotFoundError` for `vision.mcb_synthetic.planning`.

- [ ] **Step 3: Implement the minimal planner**

```python
"""Deterministic exact-quota plans for MCB V3."""

from dataclasses import dataclass
import hashlib
import random


@dataclass(frozen=True)
class SamplePlan:
    sample_index: int
    sample_id: str
    split: str
    sample_kind: str
    pose_mode: str | None
    negative_kind: str | None
    similar_object_source: str | None
    model_slot: int | None
    plan_seed: int
    scene_seed: int
    augmentation_seed: int


TRIAL_BUCKETS = {
    "train": (
        ("positive", "upright", 336),
        ("positive", "sideways", 120),
        ("positive", "inverted", 24),
        ("hard_negative", "empty_scene", 64),
        ("hard_negative", "industrial_clutter", 48),
        ("hard_negative", "similar_object", 32),
        ("hard_negative", "extreme_occlusion", 16),
    ),
    "val": (
        ("positive", "upright", 42),
        ("positive", "sideways", 15),
        ("positive", "inverted", 3),
        ("hard_negative", "empty_scene", 8),
        ("hard_negative", "industrial_clutter", 6),
        ("hard_negative", "similar_object", 4),
        ("hard_negative", "extreme_occlusion", 2),
    ),
    "test": (
        ("positive", "upright", 42),
        ("positive", "sideways", 15),
        ("positive", "inverted", 3),
        ("hard_negative", "empty_scene", 8),
        ("hard_negative", "industrial_clutter", 6),
        ("hard_negative", "similar_object", 4),
        ("hard_negative", "extreme_occlusion", 2),
    ),
}


def _seed(root, namespace, index=0):
    raw = f"{int(root)}:{namespace}:{int(index)}".encode()
    return int.from_bytes(hashlib.sha256(raw).digest()[:8], "big")


def build_trial_plans(random_seed):
    rows = []
    for split, buckets in TRIAL_BUCKETS.items():
        local = []
        for sample_kind, subtype, count in buckets:
            local.extend((sample_kind, subtype, ordinal)
                         for ordinal in range(count))
        random.Random(_seed(random_seed, f"split:{split}")).shuffle(local)
        rows.extend((split, *item) for item in local)
    random.Random(_seed(random_seed, "global")).shuffle(rows)

    source_counts = {"geometry": 0, "industrial_model": 0}
    plans = []
    for index, (split, sample_kind, subtype, ordinal) in enumerate(rows):
        pose_mode = subtype if sample_kind == "positive" else None
        negative_kind = subtype if sample_kind == "hard_negative" else None
        source = None
        slot = None
        if negative_kind == "similar_object":
            source = "geometry" if ordinal % 2 == 0 else "industrial_model"
            slot = source_counts[source]
            source_counts[source] += 1
        plans.append(SamplePlan(
            sample_index=index,
            sample_id=f"mcb_{index:06d}",
            split=split,
            sample_kind=sample_kind,
            pose_mode=pose_mode,
            negative_kind=negative_kind,
            similar_object_source=source,
            model_slot=slot,
            plan_seed=_seed(random_seed, "plan", index),
            scene_seed=_seed(random_seed, "scene", index),
            augmentation_seed=_seed(random_seed, "augmentation", index),
        ))
    if len(plans) != 800 or len({p.sample_id for p in plans}) != 800:
        raise ValueError("invalid trial plan")
    return tuple(plans)


def plan_for_index(plans, sample_index):
    index = int(sample_index)
    if index < 0 or index >= len(plans):
        raise IndexError(index)
    return plans[index]


def plan_to_metadata(plan):
    return {
        "sample_index": plan.sample_index,
        "sample_kind": plan.sample_kind,
        "pose_mode": plan.pose_mode,
        "negative_kind": plan.negative_kind,
        "similar_object_source": plan.similar_object_source,
        "model_slot": plan.model_slot,
        "plan_seed": plan.plan_seed,
        "scene_seed": plan.scene_seed,
        "augmentation_seed": plan.augmentation_seed,
    }
```

- [ ] **Step 4: Verify green**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_planning.py
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/vision/mcb_synthetic/planning.py \
        src/vision/test/test_mcb_synthetic_planning.py
git commit -m "feat: add deterministic MCB V3 plans"
```

---

### Task 2: Named Pose Modes

**Files**
- Modify: `src/vision/vision/mcb_synthetic/sampling.py`
- Test: `src/vision/test/test_mcb_synthetic_pose_modes.py`

**Interfaces**
- `PoseModeConfig`
- `sample_pose_mode(base_config, mode_config, pose_mode, seed) -> ScenePose`

- [ ] **Step 1: Write failing tests**

```python
#!/usr/bin/env python3
from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.sampling import (
    PoseModeConfig, PoseSamplingConfig, sample_pose_mode,
)


class TestPoseModes(unittest.TestCase):
    def setUp(self):
        self.base = PoseSamplingConfig(
            pickup_center_x=-1.11053,
            pickup_center_y=-0.83199,
            position_x_half_range_m=0.08,
            position_y_half_range_m=0.12,
            yaw_min_rad=-math.pi,
            yaw_max_rad=math.pi,
            roll_min_rad=math.radians(-12),
            roll_max_rad=math.radians(12),
            pitch_min_rad=math.radians(-12),
            pitch_max_rad=math.radians(12),
        )
        self.mode = PoseModeConfig(12.0, 6.0, 6.0)

    def test_upright_limit(self):
        for seed in range(50):
            pose = sample_pose_mode(self.base, self.mode, "upright", seed)
            self.assertLessEqual(abs(math.degrees(pose.roll_rad)), 12.0)
            self.assertLessEqual(abs(math.degrees(pose.pitch_rad)), 12.0)

    def test_sideways_near_ninety(self):
        for seed in range(50):
            pose = sample_pose_mode(self.base, self.mode, "sideways", seed)
            distances = (
                abs(abs(math.degrees(pose.roll_rad)) - 90.0),
                abs(abs(math.degrees(pose.pitch_rad)) - 90.0),
            )
            self.assertLessEqual(min(distances), 6.0)

    def test_inverted_near_one_eighty(self):
        for seed in range(50):
            pose = sample_pose_mode(self.base, self.mode, "inverted", seed)
            distances = (
                abs(abs(math.degrees(pose.roll_rad)) - 180.0),
                abs(abs(math.degrees(pose.pitch_rad)) - 180.0),
            )
            self.assertLessEqual(min(distances), 6.0)

    def test_unknown_mode_rejected(self):
        with self.assertRaisesRegex(ValueError, "unsupported pose_mode"):
            sample_pose_mode(self.base, self.mode, "diagonal", 1)


if __name__ == "__main__":
    unittest.main()
```

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_pose_modes.py
```

- [ ] **Step 3: Implement named sampling**

Add:

```python
@dataclass(frozen=True)
class PoseModeConfig:
    upright_tilt_deg: float = 12.0
    sideways_jitter_deg: float = 6.0
    inverted_jitter_deg: float = 6.0
```

Implement `sample_pose_mode()` with:
- upright: roll/pitch uniformly within `±upright_tilt_deg`;
- sideways: one axis centered at `±90°`, the other near zero;
- inverted: one axis centered at `±180°`, the other near zero;
- all modes retain the configured x/y range and full yaw range;
- return z as `0.0`; `generator_node.py` replaces it with `plane_safe_origin_z()`.

- [ ] **Step 4: Run new and existing tests**

```bash
python3 -m unittest -v \
  src/vision/test/test_mcb_synthetic_pose_modes.py \
  src/vision/test/test_mcb_synthetic_generator.py
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/vision/mcb_synthetic/sampling.py \
        src/vision/test/test_mcb_synthetic_pose_modes.py
git commit -m "feat: add named MCB pose modes"
```

---

### Task 3: Kind-Specific Writer Contract

**Files**
- Modify: `src/vision/vision/mcb_synthetic/writer.py`
- Test: `src/vision/test/test_mcb_synthetic_writer_v3.py`

**Interfaces**

Exact payload fields:

```python
@dataclass(frozen=True)
class SamplePayload:
    sample_id: str
    split: str
    seed: int
    scene_group_id: str
    sample_kind: str
    pose_mode: str | None
    negative_kind: str | None
    rgb_png: bytes
    depth_npy: bytes
    label_line: str
    metadata: dict
    preview_png: bytes
```

- [ ] **Step 1: Write failing tests**

```python
#!/usr/bin/env python3
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vision.mcb_synthetic.writer import DatasetWriter, SamplePayload

OBB = "0 0.1 0.1 0.2 0.1 0.2 0.2 0.1 0.2"


def make(kind, label, pose=None, negative=None):
    return SamplePayload(
        "mcb_000000", "train", 7, "scene-000000",
        kind, pose, negative,
        b"rgb", b"depth", label,
        {"sample_id": "mcb_000000", "sample_kind": kind},
        b"preview",
    )


class TestWriterV3(unittest.TestCase):
    def test_positive_rejects_empty_label(self):
        with tempfile.TemporaryDirectory() as root:
            with self.assertRaisesRegex(ValueError, "positive.*label"):
                DatasetWriter(root).write_sample(
                    make("positive", "", pose="upright")
                )

    def test_negative_rejects_nonempty_label(self):
        with tempfile.TemporaryDirectory() as root:
            with self.assertRaisesRegex(ValueError, "hard_negative.*empty"):
                DatasetWriter(root).write_sample(
                    make("hard_negative", OBB, negative="empty_scene")
                )

    def test_negative_writes_zero_bytes(self):
        with tempfile.TemporaryDirectory() as root:
            paths = DatasetWriter(root).write_sample(
                make("hard_negative", "", negative="empty_scene")
            )
            self.assertEqual(paths["label"].stat().st_size, 0)
            record = json.loads(
                (Path(root) / "manifests/samples.jsonl")
                .read_text(encoding="utf-8").strip()
            )
            self.assertEqual(record["sample_kind"], "hard_negative")
            self.assertEqual(record["negative_kind"], "empty_scene")


if __name__ == "__main__":
    unittest.main()
```

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_writer_v3.py
```

- [ ] **Step 3: Implement strict validation**

Rules:

```python
if payload.sample_kind == "positive":
    if payload.pose_mode not in ("upright", "sideways", "inverted"):
        raise ValueError("positive sample requires valid pose_mode")
    if payload.negative_kind is not None:
        raise ValueError("positive sample cannot define negative_kind")
    if not payload.label_line.strip():
        raise ValueError("positive sample requires nonempty label")
    parse_yolo_obb_line(payload.label_line)
elif payload.sample_kind == "hard_negative":
    if payload.pose_mode is not None:
        raise ValueError("hard_negative cannot define pose_mode")
    if payload.negative_kind not in (
        "empty_scene", "industrial_clutter",
        "similar_object", "extreme_occlusion",
    ):
        raise ValueError("hard_negative requires valid negative_kind")
    if payload.label_line.strip():
        raise ValueError("hard_negative label must be empty")
else:
    raise ValueError(f"invalid sample_kind: {payload.sample_kind}")
```

Write positive labels with one trailing newline. Write hard-negative labels as `b""`. Add `sample_kind`, `pose_mode`, and `negative_kind` to each manifest record.

- [ ] **Step 4: Verify green and regressions**

```bash
python3 -m unittest -v \
  src/vision/test/test_mcb_synthetic_writer_v3.py \
  src/vision/test/test_mcb_synthetic_generator.py \
  src/vision/test/test_mcb_synthetic_resilience.py
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/vision/mcb_synthetic/writer.py \
        src/vision/test/test_mcb_synthetic_writer_v3.py \
        src/vision/test/test_mcb_synthetic_generator.py
git commit -m "feat: support atomic hard-negative samples"
```

---

### Task 4: Depth Visibility

**Files**
- Create: `src/vision/vision/mcb_synthetic/visibility.py`
- Test: `src/vision/test/test_mcb_synthetic_visibility.py`

**Interfaces**

```python
@dataclass(frozen=True)
class VisibilityResult:
    valid_depth_fraction: float
    measured_visible_fraction: float
    baseline_valid_pixels: int
    visible_pixels: int
    accepted_depth_support: bool
```

Functions:
- `rasterize_polygon_mask(image_shape, polygon_xy, erosion_pixels=1)`
- `measure_depth_visibility(baseline_depth_m, occluded_depth_m, polygon_xy, depth_tolerance_m=0.008, minimum_valid_fraction=0.60, erosion_pixels=1)`
- `validate_extreme_occlusion(occluder_count, geometric_coverage_fraction, visibility, minimum_occluders=2, minimum_geometric_coverage=0.90, maximum_visible_fraction=0.15)`

- [ ] **Step 1: Write failing tests**

Cover:
- unchanged depth gives visible fraction 1.0;
- front occluder depth gives visible fraction below 0.15;
- difference `0.007 m` counts as visible;
- insufficient finite baseline depth is rejected;
- visible fraction exactly `0.15` is rejected because the contract is `< 0.15`.

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_visibility.py
```

- [ ] **Step 3: Implement**

Core computation:

```python
mask = rasterize_polygon_mask(
    baseline_depth_m.shape[:2], polygon_xy, erosion_pixels
)
finite_baseline = np.isfinite(baseline_depth_m) & (baseline_depth_m > 0)
baseline_valid = mask & finite_baseline
valid_fraction = np.count_nonzero(baseline_valid) / max(
    1, np.count_nonzero(mask)
)

finite_occluded = np.isfinite(occluded_depth_m) & (occluded_depth_m > 0)
depth_match = np.abs(occluded_depth_m - baseline_depth_m) <= 0.008
visible = baseline_valid & finite_occluded & depth_match
visible_fraction = np.count_nonzero(visible) / max(
    1, np.count_nonzero(baseline_valid)
)
```

Use `cv2.fillConvexPoly`; apply one erosion iteration when requested. Reject mismatched shapes, non-2D arrays, nonpositive tolerance, and thresholds outside `[0, 1]`.

- [ ] **Step 4: Verify green**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_visibility.py
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/vision/mcb_synthetic/visibility.py \
        src/vision/test/test_mcb_synthetic_visibility.py
git commit -m "feat: measure MCB visibility from depth"
```

---

### Task 5: Deterministic RGB Augmentation

**Files**
- Create: `src/vision/vision/mcb_synthetic/augmentation.py`
- Test: `src/vision/test/test_mcb_synthetic_augmentation.py`

**Interfaces**
- `AugmentationConfig`
- `AugmentationPlan`
- `sample_augmentation(config, seed)`
- `apply_augmentation(image_bgr, plan)`
- `augmentation_to_metadata(plan)`

- [ ] **Step 1: Write failing tests**

Assert:
- same seed gives equal plans and identical output bytes;
- output shape and `uint8` dtype equal input;
- input array is unchanged;
- disabled augmentation is pixel-identical;
- different seeds produce different plans.

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_augmentation.py
```

- [ ] **Step 3: Implement exact defaults**

```python
@dataclass(frozen=True)
class AugmentationConfig:
    enabled: bool = True
    brightness_min: float = 0.85
    brightness_max: float = 1.15
    contrast_min: float = 0.85
    contrast_max: float = 1.15
    gamma_min: float = 0.85
    gamma_max: float = 1.15
    hue_shift_max: int = 4
    saturation_scale_min: float = 0.90
    saturation_scale_max: float = 1.10
    temperature_shift_max: int = 8
    noise_std_max: float = 2.0
    shadow_probability: float = 0.25
    shadow_strength_min: float = 0.70
    shadow_strength_max: float = 0.90
    jpeg_quality_min: int = 88
    jpeg_quality_max: int = 100
```

Apply brightness/contrast, gamma, HSV, temperature, optional blurred elliptical shadow, deterministic Gaussian noise, and JPEG encode/decode. Store every sampled scalar plus the shadow ellipse in `AugmentationPlan`.

- [ ] **Step 4: Verify green**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_augmentation.py
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/vision/mcb_synthetic/augmentation.py \
        src/vision/test/test_mcb_synthetic_augmentation.py
git commit -m "feat: add deterministic RGB randomization"
```

---

### Task 6: Distractor Catalog

**Files**
- Create: `src/vision/vision/mcb_synthetic/distractors.py`
- Create: `src/vision/config/mcb_industrial_model_whitelist.yaml`
- Test: `src/vision/test/test_mcb_synthetic_distractors.py`

**Interfaces**
- `GeneratedBoxDescriptor`
- `IndustrialModelDescriptor`
- `sample_generated_box(seed, mcb_size_m)`
- `build_box_sdf(entity_name, descriptor)`
- `load_industrial_whitelist(path, workspace_root)`
- `select_industrial_model(models, model_slot, attempt)`

- [ ] **Step 1: Write failing tests**

Test exact size factors:
- x/y each `0.65–1.35 × MCB`;
- z `0.45–1.20 × MCB`;
- SDF contains exact entity name, collision and visual;
- duplicate model IDs are rejected;
- missing model paths are rejected;
- retry rotates within the industrial whitelist and never falls back to geometry.

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_distractors.py
```

- [ ] **Step 3: Implement generated families and fixed whitelist**

Generated families:
- `dark_gray_module` — `(0.16, 0.18, 0.20, 1.0)`
- `blue_enclosure` — `(0.08, 0.22, 0.55, 1.0)`
- `white_terminal` — `(0.82, 0.82, 0.78, 1.0)`
- `black_flat_controller` — `(0.03, 0.03, 0.04, 1.0)`

Whitelist candidates:

```yaml
models:
  - id: ariac_assembly_battery
    model_sdf: external/industrial_assets/ARIAC/ariac_gazebo/models/assembly_battery/model.sdf
  - id: ariac_assembly_sensor
    model_sdf: external/industrial_assets/ARIAC/ariac_gazebo/models/assembly_sensor/model.sdf
  - id: ariac_assembly_regulator
    model_sdf: external/industrial_assets/ARIAC/ariac_gazebo/models/assembly_regulator/model.sdf
  - id: ariac_assembly_pump
    model_sdf: external/industrial_assets/ARIAC/ariac_gazebo/models/assembly_pump/model.sdf
  - id: ariac_open_box
    model_sdf: external/industrial_assets/ARIAC/ariac_gazebo/models/open_box_ariac/model.sdf
```

Before committing, run the exact file check below. When one candidate path does not exist, replace that one YAML entry with an existing, manually previewed model. Runtime directory scanning remains forbidden.

- [ ] **Step 4: Verify tests and whitelist files**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_distractors.py

python3 - <<'PY'
from pathlib import Path
import yaml

data = yaml.safe_load(Path(
    "src/vision/config/mcb_industrial_model_whitelist.yaml"
).read_text(encoding="utf-8"))
missing = [
    item["model_sdf"] for item in data["models"]
    if not Path(item["model_sdf"]).is_file()
]
if missing:
    raise SystemExit("[失败] 白名单模型不存在：\n" + "\n".join(missing))
print("[通过] 白名单模型全部存在")
PY
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/vision/mcb_synthetic/distractors.py \
        src/vision/config/mcb_industrial_model_whitelist.yaml \
        src/vision/test/test_mcb_synthetic_distractors.py
git commit -m "feat: add fixed MCB distractor catalog"
```

---

### Task 7: V3 Dispatch and Scene Handlers

**Files**
- Modify: `src/vision/vision/mcb_synthetic/generator_node.py`
- Modify: `src/vision/vision/mcb_synthetic/randomization.py`
- Test: `src/vision/test/test_mcb_synthetic_dispatch.py`
- Modify: `src/vision/test/test_mcb_synthetic_generator.py`

**Interfaces**
- `attempt_seed(plan, attempt)`
- `sample_handler_name(plan)`
- `build_v3_identity(plan, attempt)`
- node methods:
  - `_make_positive_sample`
  - `_make_empty_scene_sample`
  - `_make_industrial_clutter_sample`
  - `_make_similar_object_sample`
  - `_make_extreme_occlusion_sample`

- [ ] **Step 1: Write failing pure dispatch tests**

```python
def test_attempt_seed(self):
    self.assertEqual(attempt_seed(plan, 0), plan.scene_seed)
    self.assertEqual(attempt_seed(plan, 1),
                     plan.scene_seed + 1000003)

def test_handler_mapping(self):
    self.assertEqual(sample_handler_name(positive_plan), "positive")
    self.assertEqual(sample_handler_name(empty_plan), "empty_scene")
    self.assertEqual(sample_handler_name(clutter_plan),
                     "industrial_clutter")
    self.assertEqual(sample_handler_name(similar_plan), "similar_object")
    self.assertEqual(sample_handler_name(extreme_plan),
                     "extreme_occlusion")
```

Also assert `build_v3_identity()` contains:
`sample_id`, `split`, `sample_kind`, `pose_mode`, `negative_kind`,
`plan_seed`, `attempt_seed`, and `scene_group_id`.

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_dispatch.py
```

- [ ] **Step 3: Implement pure helpers and split `_make_sample()`**

```python
def attempt_seed(plan, attempt):
    return int(plan.scene_seed) + int(attempt) * 1000003


def sample_handler_name(plan):
    if plan.sample_kind == "positive":
        return "positive"
    if plan.sample_kind == "hard_negative" and plan.negative_kind in (
        "empty_scene", "industrial_clutter",
        "similar_object", "extreme_occlusion",
    ):
        return plan.negative_kind
    raise GenerationError("INVALID_SAMPLE_PLAN", repr(plan))
```

Run-loop:
1. create `plans = build_trial_plans(random_seed)`;
2. use `plan_for_index(plans, index)`;
3. keep the plan immutable through retries;
4. dispatch one named handler;
5. record plan fields and attempt seed in rejections;
6. call `_cleanup()` after every attempt.

Handler behavior:
- positive: spawn MCB, named pose, safe z, synchronized capture, truth projection, OBB, augmentation, positive payload.
- empty scene: no dataset entity, stable capture, augmentation, empty label.
- industrial clutter: 1–3 generated boxes, stable capture, empty label.
- similar object: geometry or fixed industrial model according to plan, stable capture, empty label.
- hard-negative previews contain no green OBB; add only a small review caption.

Change metadata schema to `2` and retain all current camera, TF, depth, projection and truth sections.

- [ ] **Step 4: Run pure tests and build**

```bash
python3 -m unittest -v \
  src/vision/test/test_mcb_synthetic_planning.py \
  src/vision/test/test_mcb_synthetic_pose_modes.py \
  src/vision/test/test_mcb_synthetic_writer_v3.py \
  src/vision/test/test_mcb_synthetic_augmentation.py \
  src/vision/test/test_mcb_synthetic_distractors.py \
  src/vision/test/test_mcb_synthetic_dispatch.py \
  src/vision/test/test_mcb_synthetic_capture.py \
  src/vision/test/test_mcb_synthetic_resilience.py \
  src/vision/test/test_mcb_synthetic_generator.py

colcon build --symlink-install --packages-select vision \
  --event-handlers console_direct+
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/vision/mcb_synthetic/generator_node.py \
        src/vision/vision/mcb_synthetic/randomization.py \
        src/vision/test/test_mcb_synthetic_dispatch.py \
        src/vision/test/test_mcb_synthetic_generator.py
git commit -m "feat: dispatch MCB V3 sample kinds"
```

---

### Task 8: Two-Pass Extreme Occlusion

**Files**
- Modify: `src/vision/vision/mcb_synthetic/generator_node.py`
- Modify: `src/vision/vision/mcb_synthetic/randomization.py`
- Modify: `src/vision/test/test_mcb_synthetic_visibility.py`
- Modify: `src/vision/test/test_mcb_synthetic_dispatch.py`

**Interfaces**
- `ExtremeOccluderPlan`
- `sample_extreme_occluders(seed, target_size_m, minimum_count=2, maximum_count=3, minimum_coverage=0.90, maximum_coverage=0.98)`

- [ ] **Step 1: Add failing acceptance tests**

Assert:
- 2 occluders, coverage 0.91, valid depth 0.70 and visible 0.10 pass;
- 1 occluder raises `OCCLUDER_COUNT_TOO_SMALL`;
- coverage 0.89 raises `GEOMETRIC_COVERAGE_TOO_SMALL`;
- invalid depth support raises `BASELINE_DEPTH_SUPPORT_TOO_SMALL`;
- visible fraction 0.15 raises `MEASURED_VISIBILITY_TOO_HIGH`.

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v \
  src/vision/test/test_mcb_synthetic_visibility.py \
  src/vision/test/test_mcb_synthetic_dispatch.py
```

- [ ] **Step 3: Implement the exact two-pass sequence**

1. spawn and place MCB without occluders;
2. mark scene changed;
3. capture stable baseline RGB-D;
4. project the MCB and convert baseline depth to metres;
5. generate 2–3 front occluders with proposed coverage 0.90–0.98;
6. mark scene changed again;
7. capture stable occluded RGB-D;
8. call `measure_depth_visibility()`;
9. enforce every threshold;
10. save only the occluded RGB-D with an empty label.

Metadata:

```python
"visibility": {
    "occlusion_mode": "extreme_depth_confirmed",
    "occluder_count": len(extreme.occluders),
    "geometric_coverage_fraction":
        extreme.geometric_coverage_fraction,
    "valid_depth_fraction": measured.valid_depth_fraction,
    "measured_visible_fraction":
        measured.measured_visible_fraction,
    "depth_tolerance_m": 0.008,
    "estimate_quality": "depth_confirmed",
}
```

- [ ] **Step 4: Run tests and build**

```bash
python3 -m unittest -v \
  src/vision/test/test_mcb_synthetic_visibility.py \
  src/vision/test/test_mcb_synthetic_dispatch.py \
  src/vision/test/test_mcb_synthetic_generator.py \
  src/vision/test/test_mcb_synthetic_capture.py \
  src/vision/test/test_mcb_synthetic_resilience.py

colcon build --symlink-install --packages-select vision \
  --event-handlers console_direct+
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/vision/mcb_synthetic/generator_node.py \
        src/vision/vision/mcb_synthetic/randomization.py \
        src/vision/vision/mcb_synthetic/visibility.py \
        src/vision/test/test_mcb_synthetic_visibility.py \
        src/vision/test/test_mcb_synthetic_dispatch.py
git commit -m "feat: add depth-confirmed extreme occlusion"
```

---

### Task 9: Configuration and V3 Audit

**Files**
- Modify: `src/vision/config/mcb_synthetic_dataset.yaml`
- Modify: `src/vision/launch/mcb_synthetic_dataset.launch.py`
- Create: `src/vision/vision/mcb_synthetic/audit.py`
- Modify: current `mcb_dataset_audit` entry-point module
- Test: `src/vision/test/test_mcb_synthetic_audit_v3.py`

**Interfaces**
- `AuditSummary`
- `audit_dataset(dataset_root)`
- `validate_trial_quota(summary)`

- [ ] **Step 1: Write failing audit tests**

Test:
- hard negative with nonempty label reports `NEGATIVE_LABEL_NOT_EMPTY`;
- positive with empty label reports `POSITIVE_LABEL_EMPTY`;
- manifest/metadata semantic mismatch reports an error;
- an exact synthetic 800-record manifest passes quota validation;
- one missing inverted record fails quota validation.

- [ ] **Step 2: Verify red**

```bash
python3 -m unittest -v src/vision/test/test_mcb_synthetic_audit_v3.py
```

- [ ] **Step 3: Add exact defaults and audit**

YAML additions:

```yaml
plan_profile: "trial_800"
train_ratio: 0.80
val_ratio: 0.10
test_ratio: 0.10
upright_tilt_deg: 12.0
sideways_jitter_deg: 6.0
inverted_jitter_deg: 6.0
rgb_augmentation_enabled: true
extreme_minimum_occluders: 2
extreme_maximum_occluders: 3
extreme_minimum_geometric_coverage: 0.90
extreme_maximum_geometric_coverage: 0.98
extreme_minimum_valid_depth_fraction: 0.60
extreme_maximum_visible_fraction: 0.15
extreme_depth_tolerance_m: 0.008
extreme_mask_erosion_pixels: 1
industrial_model_whitelist:
  "src/vision/config/mcb_industrial_model_whitelist.yaml"
```

Launch additions:

```python
("plan_profile", "trial_800"),
("rgb_augmentation_enabled", "true"),
```

Audit checks:
- every manifest path exists;
- positive labels parse and are nonempty;
- negative labels exist and are zero bytes;
- metadata agrees with manifest;
- schema version is 2;
- exact split, pose, negative-kind and similar-source quotas hold.

- [ ] **Step 4: Run complete unit suite and build**

```bash
python3 -m unittest discover \
  -s src/vision/test \
  -p 'test_mcb_synthetic*.py' \
  -v

git diff --check

colcon build --symlink-install --packages-select vision \
  --event-handlers console_direct+
```

- [ ] **Step 5: Commit**

```bash
git add src/vision/config/mcb_synthetic_dataset.yaml \
        src/vision/launch/mcb_synthetic_dataset.launch.py \
        src/vision/vision/mcb_synthetic/audit.py \
        src/vision/vision/mcb_synthetic/generator_node.py \
        src/vision/test/test_mcb_synthetic_audit_v3.py
git commit -m "feat: configure and audit MCB V3 datasets"
```

---

### Task 10: 16-Sample Functional Matrix

**Files**
- Create: `src/vision/config/mcb_synthetic_matrix16.yaml`
- Create: `src/vision/scripts/run_mcb_v3_matrix16.sh`
- Create: `src/vision/scripts/check_mcb_v3_matrix16.py`
- Create after run: `docs/superpowers/verification/2026-08-06-mcb-v3-matrix16.md`

- [ ] **Step 1: Define exact matrix**

```text
upright positive 3
sideways positive 2
inverted positive 1
empty_scene 2
industrial_clutter 2
similar geometry 2
similar industrial_model 2
extreme_occlusion 2
```

Include train, val, and test in the explicit profile.

- [ ] **Step 2: Implement checker**

Checker requires:
- 16 committed records;
- 6 valid positive labels;
- 10 zero-byte negative labels;
- every mode count exact;
- schema version 2;
- both extreme samples meet every threshold;
- no incomplete sample.

- [ ] **Step 3: Run against existing Gazebo scene**

```bash
cd /root/ros2_ws/ur5e_grasp_ws
deactivate 2>/dev/null || true
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
source install/setup.bash

RUN_ID="$(date +%Y%m%d_%H%M%S)"
ROOT="datasets/mcb_obb_synth_v3_matrix16_${RUN_ID}"

bash src/vision/scripts/run_mcb_v3_matrix16.sh "${ROOT}"
python3 src/vision/scripts/check_mcb_v3_matrix16.py "${ROOT}"
```

Expected runtime: about 1–8 minutes.

- [ ] **Step 4: Review contact sheet**

Verify all OBBs, named poses, negative previews, industrial models, extreme occlusion and absence of stale frames. Record dataset path and checker output in the verification document.

- [ ] **Step 5: Commit**

```bash
git add src/vision/config/mcb_synthetic_matrix16.yaml \
        src/vision/scripts/run_mcb_v3_matrix16.sh \
        src/vision/scripts/check_mcb_v3_matrix16.py \
        docs/superpowers/verification/2026-08-06-mcb-v3-matrix16.md
git commit -m "test: verify MCB V3 functional matrix"
```

---

### Task 11: 80-Sample Reliability Gate

**Files**
- Create: `src/vision/config/mcb_synthetic_trial80.yaml`
- Create: `src/vision/scripts/check_mcb_v3_trial80.py`
- Create after run: `docs/superpowers/verification/2026-08-06-mcb-v3-trial80.md`

- [ ] **Step 1: Define exact scaled quota**

```text
train 64, val 8, test 8
positive 60: upright 42, sideways 15, inverted 3
hard negative 20:
  empty 8, clutter 6, similar 4, extreme 2
similar: geometry 2, industrial 2
```

- [ ] **Step 2: Run generation**

```bash
RUN_ID="$(date +%Y%m%d_%H%M%S)"
ROOT="datasets/mcb_obb_synth_v3_trial80_${RUN_ID}"

ros2 launch vision mcb_synthetic_dataset.launch.py \
  dataset_root:="${ROOT}" \
  plan_profile:=trial_80 \
  num_samples:=80 \
  start_index:=0 \
  random_seed:=20260805 \
  resume:=false \
  rgb_augmentation_enabled:=true \
  use_sim_time:=true
```

Expected runtime: about 3–30 minutes.

- [ ] **Step 3: Run reliability checker**

Require exact quotas, zero structural errors, all visibility thresholds, no exhausted sample, at most 40 rejected attempts, and no single rejection reason over 75% of all rejections.

- [ ] **Step 4: Review previews**

Review 12 random positives, every hard negative, all inverted samples and both extreme samples. Record findings and rejection statistics.

- [ ] **Step 5: Commit**

```bash
git add src/vision/config/mcb_synthetic_trial80.yaml \
        src/vision/scripts/check_mcb_v3_trial80.py \
        docs/superpowers/verification/2026-08-06-mcb-v3-trial80.md
git commit -m "test: pass MCB V3 eighty-sample gate"
```

---

### Task 12: Full 800-Sample Trial

**Files**
- Create: `src/vision/scripts/check_mcb_v3_trial800.py`
- Create after run: `docs/superpowers/verification/2026-08-06-mcb-v3-trial800.md`

- [ ] **Step 1: Check resources**

```bash
df -h /root/ros2_ws/ur5e_grasp_ws
```

Reserve at least 8 GiB free. Expected runtime is roughly 30 minutes to 5 hours; do not train YOLO or compile large workspaces simultaneously.

- [ ] **Step 2: Generate resumably**

```bash
RUN_ID="$(date +%Y%m%d_%H%M%S)"
ROOT="datasets/mcb_obb_synth_v3_trial800_${RUN_ID}"
printf '%s\n' "${ROOT}" > /tmp/mcb_v3_trial800_root.txt

ros2 launch vision mcb_synthetic_dataset.launch.py \
  dataset_root:="${ROOT}" \
  plan_profile:=trial_800 \
  num_samples:=800 \
  start_index:=0 \
  random_seed:=20260805 \
  resume:=false \
  rgb_augmentation_enabled:=true \
  use_sim_time:=true
```

Resume with the same root and seed, changing only `resume:=true`.

- [ ] **Step 3: Audit exact quotas**

```bash
ROOT="$(cat /tmp/mcb_v3_trial800_root.txt)"
ros2 run vision mcb_dataset_audit --dataset-root "${ROOT}"
python3 src/vision/scripts/check_mcb_v3_trial800.py "${ROOT}"
```

Required totals:

```text
train 640, val 80, test 80
positive 600, hard_negative 200
upright 420, sideways 150, inverted 30
empty 80, clutter 60, similar 40, extreme 20
similar geometry 20, similar industrial_model 20
```

- [ ] **Step 4: YOLO loader smoke check**

After Gazebo finishes:

```bash
source .venvs/yolo26/bin/activate
ROOT="$(cat /tmp/mcb_v3_trial800_root.txt)"

python3 - "${ROOT}" <<'PY'
from pathlib import Path
import sys
from ultralytics import YOLO

root = Path(sys.argv[1]).resolve()
model = YOLO("models/yolo26m-obb.pt")
print(model.val(
    data=str(root / "data.yaml"),
    imgsz=1280,
    batch=1,
    split="val",
    device=0,
    workers=2,
    plots=False,
))
PY
```

- [ ] **Step 5: Record evidence and commit**

Record dataset root, manifest SHA-256, exact quota output, audit output, rejection statistics, contact sheet, loader result and limitations.

```bash
git add src/vision/scripts/check_mcb_v3_trial800.py \
        docs/superpowers/verification/2026-08-06-mcb-v3-trial800.md
git commit -m "test: validate MCB V3 eight-hundred-sample trial"
```

---

## Final Verification

```bash
cd /root/ros2_ws/ur5e_grasp_ws
deactivate 2>/dev/null || true
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 -m unittest discover \
  -s src/vision/test \
  -p 'test_mcb_synthetic*.py' \
  -v

git diff --check

colcon build --symlink-install --packages-select vision \
  --event-handlers console_direct+

git status --short
```

V3 is complete only when:
- all synthetic tests pass;
- `vision` builds;
- matrix16, trial80 and trial800 verification documents exist;
- trial800 audit reports exact quotas and zero structural errors;
- positives all have valid OBB labels;
- hard negatives all have zero-byte labels;
- all extreme samples pass depth-confirmed visibility;
- the same seed and index reproduce the same plan;
- resume does not change plans;
- no dataset-owned Gazebo entities remain.
