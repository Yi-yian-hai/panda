# Workpiece Profile、RGB-D Measurement 与 Spec Resolution Phase 1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在不改变 Matrix80 已验证数据契约和 Gazebo 数据集安全边界的前提下，增加可插拔 Workpiece Catalog、纯 Python RGB-D 距离/平面尺寸测量、仅面向真实产品的几何规格解析，并让当前 MCB generator 最小接入 legacy simulation Profile。

**Architecture:** 在 `vision` 顶层新增三个无 ROS 依赖的职责模块：Profile/Catalog、RGB-D Measurement、Spec Resolver。Catalog YAML 同时保存 simulation surrogate 与真实 CHINT product，但 resolver 通过 role 和 eligibility 双重过滤；generator 继续固定绑定 `dg_mcb_2p_dataset_static`，只从 Profile 读取 class/identity 并追加 schema-v2-compatible metadata，不泛化 writer、audit、quota 或 Matrix80 checker。

**Tech Stack:** Python 3.10、dataclasses、PyYAML、NumPy、OpenCV、pytest/unittest、ROS 2 Humble ament/colcon。

## Global Constraints

- 基线是 commit `a92f6a67b638769eb39c5bb15952ffe5c309d69c`，其 Design Spec 是 `docs/superpowers/specs/2026-08-07-workpiece-profile-measurement-spec-resolution-design.md`。
- 严格执行 RED -> GREEN -> regression -> commit；任何 production function 都必须先有因功能缺失而失败的测试。
- 不修改或删除 `/root/ros2_ws/mcb_v3_datasets/mcb_obb_synth_v3_matrix80_20260806_221112`，不启动正式 800 张生成。
- 不改变 Matrix80 geometry、seed、sample index、sample ID、quota、manifest、已生成数据或确定性计划。
- 当前 generator 必须继续绑定 `dg_mcb_2p_dataset_static`，不得把它改名、alias 或标记为 `chint_nxb63_2p`。
- `dg_mcb_2p_dataset_static` 必须是 `profile_role: simulation_surrogate`、`spec_resolver_eligible: false`。
- `chint_nxb63_2p` 必须是 `profile_role: physical_product`、`spec_resolver_eligible: true`。
- 默认真实规格 resolver 只能比较 `profile_role == physical_product` 且 `spec_resolver_eligible == true` 的 Profile。
- 所有长度、距离使用 metres；所有角度使用 radians。
- CHINT CAD `raw_cad_bbox_m` 来源是 STL vertex AABB，不是厂家 datasheet；没有证据时 `manufacturer_nominal_dimensions_m` 保持 `null`。
- 单顶视 RGB-D 不伪造 height；Phase 1 MeasurementResult 的 `height_m` 为 `None`。
- `GazeboDatasetClient` 白名单、required scene entity gate、`SCENE_INCOMPLETE`、resume/quarantine/rejection 语义不得弱化。
- 不把新逻辑堆入 `generator_node.py`；该文件只允许 Profile 选择、兼容验证、class ID 和 metadata 接线。
- 不实现真正多目标生成、多类 writer/audit、真机 inference、灯光扩展、Gazebo 自动重启、OCR、外观细分类或真实 CHINT collision。
- 三个 `dg_real_chint_*` 缺少 collision 必须留在未来 Physical Workpiece Qualification，不得在 Phase 1 中修复或掩盖。

---

## File Structure

### 新增生产文件

- `src/vision/vision/workpiece_profile.py`
  - immutable Profile/Catalog 类型、强校验、unique-key YAML loader、metadata serialization。
- `src/vision/vision/workpiece_measurement.py`
  - depth normalization、OBB mask/erosion、robust filtering、pinhole backprojection、distance 与 planar extent。
- `src/vision/vision/workpiece_spec_resolver.py`
  - eligible physical product 候选过滤、tolerance、评分与 ambiguity。
- `src/vision/config/workpiece_catalog.yaml`
  - 一个 legacy simulation surrogate 和三个 CHINT physical products。

### 新增测试文件

- `src/vision/test/test_workpiece_profile.py`
- `src/vision/test/test_workpiece_measurement_depth.py`
- `src/vision/test/test_workpiece_measurement_geometry.py`
- `src/vision/test/test_workpiece_spec_resolver.py`

### 最小修改文件

- `src/vision/package.xml`
  - 显式声明 `python3-yaml`、`python3-numpy`，OpenCV 依赖保持现状。
- `src/vision/vision/mcb_synthetic/generator_node.py`
  - 固定 legacy Profile 加载/验证、label class ID、schema-v2 additions。
- `src/vision/test/test_mcb_synthetic_generator.py`
  - schema compatibility、固定 Profile binding、metadata additions。
- `src/vision/test/test_mcb_synthetic_static_model.py`
  - legacy SDF geometry 与 Profile 一致性。

### 最终验证文件

- `docs/superpowers/verification/2026-08-07-workpiece-profile-measurement-spec-resolution.md`
  - 记录 fresh tests、syntax、diff check、build 和工作树证据。

---

## Shared Interfaces

后续 Task 必须使用以下精确名称，禁止在实现中随意改名。

### `vision.workpiece_profile`

```python
@dataclass(frozen=True)
class AxisDimensions:
    x: float
    y: float
    z: float

@dataclass(frozen=True)
class SemanticDimensions:
    length: float
    width: float
    height: float

@dataclass(frozen=True)
class SemanticAxisMapping:
    length: str
    width: str
    height: str

@dataclass(frozen=True)
class WorkpieceGeometry:
    raw_cad_bbox_m: AxisDimensions | None
    semantic_dimensions_m: SemanticDimensions
    semantic_axis_mapping: SemanticAxisMapping
    manufacturer_nominal_dimensions_m: SemanticDimensions | None

@dataclass(frozen=True)
class GazeboModelReference:
    package: str
    model: str
    sdf: str
    collision: str | None

@dataclass(frozen=True)
class WorkpieceProfile:
    workpiece_id: str
    class_id: int
    class_name: str
    family: str
    manufacturer: str | None
    model_variant: str
    profile_role: str
    spec_resolver_eligible: bool
    gazebo: GazeboModelReference
    geometry: WorkpieceGeometry
    specification: Mapping[str, object]
    pose_modes: Mapping[str, object]
    grasp: Mapping[str, object]
    provenance: Mapping[str, object]

    @classmethod
    def from_mapping(
        cls,
        workpiece_id: str,
        value: Mapping[str, object],
    ) -> "WorkpieceProfile": ...

@dataclass(frozen=True)
class WorkpieceCatalog:
    profiles: tuple[WorkpieceProfile, ...]

    def get(self, workpiece_id: str) -> WorkpieceProfile: ...
    def spec_resolver_candidates(
        self,
        class_id: int,
        class_name: str | None = None,
        family: str | None = None,
    ) -> tuple[WorkpieceProfile, ...]: ...

def load_workpiece_catalog(path: str | Path) -> WorkpieceCatalog: ...
def profile_identity_metadata(profile: WorkpieceProfile) -> dict: ...
def profile_geometry_metadata(profile: WorkpieceProfile) -> dict: ...
```

### `vision.workpiece_measurement`

```python
@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    camera_frame: str

@dataclass(frozen=True)
class OrientedBox:
    center_u: float
    center_v: float
    long_side_px: float
    short_side_px: float
    angle_rad: float

@dataclass(frozen=True)
class MeasurementConfig:
    min_depth_m: float = 0.05
    max_depth_m: float = 5.0
    erosion_pixels: int = 1
    minimum_valid_depth_fraction: float = 0.60
    minimum_filtered_points: int = 16
    minimum_retained_fraction: float = 0.50
    mad_threshold: float = 3.5
    zero_mad_tolerance_m: float = 0.002
    lower_extent_percentile: float = 2.5
    upper_extent_percentile: float = 97.5
    maximum_plane_residual_m: float = 0.008
    minimum_extent_m: float = 0.001
    maximum_extent_m: float = 1.0

@dataclass(frozen=True)
class MeasurementResult:
    valid: bool
    failure_reason: str | None
    valid_depth_fraction: float
    retained_depth_fraction: float
    sampled_pixel_count: int
    valid_depth_count: int
    filtered_depth_count: int
    distance_camera_m: float | None
    median_depth_z_m: float | None
    long_side_m: float | None
    short_side_m: float | None
    height_m: None
    estimate_quality: str
    camera_frame: str

@dataclass(frozen=True)
class DepthSampleResult:
    valid: bool
    failure_reason: str | None
    pixel_u: numpy.ndarray
    pixel_v: numpy.ndarray
    depth_m: numpy.ndarray
    sampled_pixel_count: int
    valid_depth_count: int
    filtered_depth_count: int
    valid_depth_fraction: float
    retained_depth_fraction: float
    median_depth_z_m: float | None

def depth_to_metres(depth_image: object, encoding: str) -> numpy.ndarray: ...
def build_eroded_obb_mask(
    image_shape: tuple[int, int],
    obb: OrientedBox,
    erosion_pixels: int,
) -> numpy.ndarray: ...
def select_robust_depth_samples(
    depth_m: numpy.ndarray,
    mask: numpy.ndarray,
    config: MeasurementConfig,
) -> DepthSampleResult: ...
def backproject_pixels(
    u: numpy.ndarray,
    v: numpy.ndarray,
    depth_m: numpy.ndarray,
    intrinsics: CameraIntrinsics,
) -> numpy.ndarray: ...
def measure_workpiece_rgbd(
    depth_image: object,
    encoding: str,
    intrinsics: CameraIntrinsics,
    obb: OrientedBox,
    config: MeasurementConfig = MeasurementConfig(),
) -> MeasurementResult: ...
```

### `vision.workpiece_spec_resolver`

```python
@dataclass(frozen=True)
class ResolverConfig:
    absolute_tolerance_m: Mapping[str, float]
    relative_tolerance: Mapping[str, float]
    ambiguity_margin: float = 0.05

@dataclass(frozen=True)
class CandidateMatch:
    workpiece_id: str
    geometry_error: float
    confidence: float
    dimension_errors: Mapping[str, float]

@dataclass(frozen=True)
class SpecResolutionResult:
    status: str
    candidate: str | None
    confidence: float | None
    geometry_error: float | None
    compared_dimensions: tuple[str, ...]
    ambiguous_candidates: tuple[CandidateMatch, ...]
    reason: str

def resolve_workpiece_spec(
    *,
    class_id: int,
    measurement: MeasurementResult,
    catalog: WorkpieceCatalog,
    config: ResolverConfig,
    class_name: str | None = None,
    family: str | None = None,
) -> SpecResolutionResult: ...
```

Resolver 的 Phase 1 measured-to-semantic mapping 固定为：

```text
MeasurementResult.long_side_m  -> semantic length
MeasurementResult.short_side_m -> semantic width
MeasurementResult.height_m     -> 不比较，因为恒为 None
```

---

### Task 1: Workpiece Profile 数据模型与强校验

**Files:**
- Create: `src/vision/vision/workpiece_profile.py`
- Create: `src/vision/test/test_workpiece_profile.py`

**Interfaces:**
- Consumes: Python mappings and explicit SI geometry values。
- Produces: `AxisDimensions`、`SemanticDimensions`、`SemanticAxisMapping`、`WorkpieceGeometry`、`GazeboModelReference`、`WorkpieceProfile`、`WorkpieceCatalog` and `WorkpieceCatalog.get()`。

- [ ] **Step 1: 写合法 Profile 和 role/eligibility 的 RED tests**

在 `test_workpiece_profile.py` 定义最小 fixture factory，并先写：

```python
def test_valid_simulation_surrogate_is_not_resolver_eligible():
    profile = make_profile(
        workpiece_id="dg_mcb_2p_dataset_static",
        profile_role="simulation_surrogate",
        spec_resolver_eligible=False,
        raw_cad_bbox_m=None,
    )
    assert profile.workpiece_id == "dg_mcb_2p_dataset_static"
    assert profile.spec_resolver_eligible is False


def test_valid_physical_product_can_be_resolver_eligible():
    profile = make_chint_nxb63_profile()
    assert profile.profile_role == "physical_product"
    assert profile.spec_resolver_eligible is True


def test_surrogate_cannot_be_resolver_eligible():
    with pytest.raises(ValueError, match="SURROGATE_RESOLVER_ELIGIBILITY_FORBIDDEN"):
        make_profile(
            profile_role="simulation_surrogate",
            spec_resolver_eligible=True,
        )
```

- [ ] **Step 2: 运行 RED，确认因模块不存在而失败**

Run:

```bash
python3 -m pytest src/vision/test/test_workpiece_profile.py -q
```

Expected: collection FAIL，`ModuleNotFoundError: No module named 'vision.workpiece_profile'`。

- [ ] **Step 3: 写字段与几何校验 RED tests**

增加独立 tests：

```python
def test_missing_class_id_is_rejected():
    data = valid_profile_data()
    del data["class_id"]
    with pytest.raises(ValueError, match="PROFILE_FIELD_REQUIRED: class_id"):
        WorkpieceProfile.from_mapping("candidate", data)


@pytest.mark.parametrize("value", [0.0, -0.01, math.nan, math.inf])
def test_nonpositive_or_nonfinite_semantic_dimension_is_rejected(value):
    data = valid_profile_data()
    data["geometry"]["semantic_dimensions_m"]["length"] = value
    with pytest.raises(ValueError, match="INVALID_SEMANTIC_DIMENSION"):
        WorkpieceProfile.from_mapping("candidate", data)


def test_raw_cad_axis_mapping_must_match_semantic_dimensions():
    data = chint_nxb63_data()
    data["geometry"]["semantic_axis_mapping"]["length"] = "x"
    with pytest.raises(ValueError, match="SEMANTIC_AXIS_VALUE_MISMATCH"):
        WorkpieceProfile.from_mapping("chint_nxb63_2p", data)


def test_raw_cad_axis_mapping_cannot_reuse_axis():
    data = chint_nxb63_data()
    data["geometry"]["semantic_axis_mapping"]["width"] = "y"
    with pytest.raises(ValueError, match="SEMANTIC_AXIS_MAPPING_NOT_BIJECTIVE"):
        WorkpieceProfile.from_mapping("chint_nxb63_2p", data)
```

明确测试 `manufacturer_nominal_dimensions_m=None` 被保留，不能回填 CAD AABB。

- [ ] **Step 4: 写 Catalog 重复和 class mapping RED tests**

```python
def test_duplicate_workpiece_id_is_rejected():
    first = make_profile(workpiece_id="duplicate")
    second = make_profile(workpiece_id="duplicate")
    with pytest.raises(ValueError, match="DUPLICATE_WORKPIECE_ID"):
        WorkpieceCatalog((first, second))


def test_same_class_id_cannot_map_to_different_name():
    mcb = make_profile(workpiece_id="mcb", class_id=0, class_name="mcb", family="mcb")
    conflict = make_profile(
        workpiece_id="conflict", class_id=0, class_name="relay", family="relay"
    )
    with pytest.raises(ValueError, match="CLASS_MAPPING_CONFLICT"):
        WorkpieceCatalog((mcb, conflict))


def test_same_class_name_cannot_map_to_different_id():
    first = make_profile(workpiece_id="first", class_id=0, class_name="mcb")
    second = make_profile(workpiece_id="second", class_id=3, class_name="mcb")
    with pytest.raises(ValueError, match="CLASS_MAPPING_CONFLICT"):
        WorkpieceCatalog((first, second))
```

- [ ] **Step 5: 运行新增 tests，确认缺少类型/API 的预期失败**

Run the same pytest command。Expected: FAIL 指向缺失 dataclasses、`from_mapping()` 或校验，而不是 fixture typo。

- [ ] **Step 6: 最小 GREEN 实现 Profile/Catalog**

实现：

- frozen dataclasses。
- `WorkpieceProfile.from_mapping(workpiece_id, mapping)`。
- required field 显式检查，禁止用 `dict.get()` 把缺失和 `null` 混为一谈。
- finite positive SI dimension validation。
- raw bbox 存在时 mapping 必须是 `x/y/z` bijection，semantic value 用 `math.isclose(..., rel_tol=1e-9, abs_tol=1e-12)` 对应 raw value。
- raw bbox 为 `None` 时仍校验 mapping 是 bijection，但不做 raw numeric equality。
- eligible Profile 必须是 `physical_product`；surrogate eligible 直接拒绝。
- Catalog 同时维护 ID uniqueness、`class_id -> (class_name, family)` 和 `class_name -> class_id` 一致性。
- `get()` 对未知 ID 抛 `KeyError("UNKNOWN_WORKPIECE_ID: ...")`。

不实现 YAML loading、metadata serialization 或 resolver scoring。

- [ ] **Step 7: 运行 GREEN 和已有 dependency-light geometry tests**

```bash
python3 -m pytest src/vision/test/test_workpiece_profile.py -q
python3 -m pytest \
  src/vision/test/test_mcb_synthetic_model_geometry.py \
  src/vision/test/test_mcb_synthetic_projection.py -q
```

Expected: all PASS。

- [ ] **Step 8: Commit**

```bash
git add src/vision/vision/workpiece_profile.py src/vision/test/test_workpiece_profile.py
git commit -m "feat: add validated workpiece profile model"
```

---

### Task 2: Unique-key Catalog YAML 与四个 Phase 1 Profiles

**Files:**
- Modify: `src/vision/vision/workpiece_profile.py`
- Modify: `src/vision/test/test_workpiece_profile.py`
- Create: `src/vision/config/workpiece_catalog.yaml`
- Modify: `src/vision/package.xml`
- Test: `src/vision/test/test_workpiece_profile.py`

**Interfaces:**
- Consumes: Catalog YAML with top-level `workpieces` mapping。
- Produces: `load_workpiece_catalog(path) -> WorkpieceCatalog`、`profile_identity_metadata()`、`profile_geometry_metadata()`。

- [ ] **Step 1: 写 YAML loading 和 duplicate-key RED tests**

```python
def test_catalog_yaml_loads_four_phase_one_profiles():
    catalog = load_workpiece_catalog(CATALOG_PATH)
    assert tuple(profile.workpiece_id for profile in catalog.profiles) == (
        "dg_mcb_2p_dataset_static",
        "chint_nxb63_2p",
        "chint_cjx2",
        "chint_sak25",
    )


def test_duplicate_yaml_workpiece_key_is_rejected(tmp_path):
    path = tmp_path / "duplicate.yaml"
    path.write_text(
        "workpieces:\n  duplicate: {}\n  duplicate: {}\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="DUPLICATE_YAML_KEY: duplicate"):
        load_workpiece_catalog(path)
```

Expected initial failure: `load_workpiece_catalog` 不存在或 Catalog 文件不存在。

- [ ] **Step 2: 写双 MCB 身份边界 RED tests**

```python
def test_legacy_and_chint_mcb_are_independent_profiles():
    catalog = load_workpiece_catalog(CATALOG_PATH)
    legacy = catalog.get("dg_mcb_2p_dataset_static")
    physical = catalog.get("chint_nxb63_2p")
    assert legacy != physical
    assert legacy.manufacturer is None
    assert legacy.profile_role == "simulation_surrogate"
    assert legacy.spec_resolver_eligible is False
    assert physical.manufacturer == "chint"
    assert physical.model_variant == "nxb63_2p"
    assert physical.profile_role == "physical_product"
    assert physical.spec_resolver_eligible is True
```

- [ ] **Step 3: 写 CHINT provenance 和 geometry RED tests**

明确断言：

```python
def test_chint_nxb63_preserves_raw_and_semantic_axes():
    profile = load_workpiece_catalog(CATALOG_PATH).get("chint_nxb63_2p")
    assert profile.geometry.raw_cad_bbox_m == AxisDimensions(
        x=0.081,
        y=0.0749568621,
        z=0.0358000082,
    )
    assert profile.geometry.semantic_dimensions_m == SemanticDimensions(
        length=0.0749568621,
        width=0.0358000082,
        height=0.081,
    )
    assert profile.geometry.semantic_axis_mapping == SemanticAxisMapping(
        length="y", width="z", height="x"
    )
    assert profile.geometry.manufacturer_nominal_dimensions_m is None
    assert profile.provenance["geometry_source"] == "stl_vertex_aabb"
    assert profile.provenance["manufacturer_datasheet_verified"] is False
```

并断言 CJX2 与 SAK-2.5：

- `chint_cjx2`: class 1 / `contactor`，raw `(0.045, 0.075, 0.0805)`，semantic `length=y, width=x, height=z`。
- `chint_sak25`: class 2 / `terminal`，raw `(0.04106, 0.0065, 0.040)`，semantic `length=x, width=y, height=z`。
- 两者 `manufacturer_nominal_dimensions_m is None`、`geometry_source == stl_vertex_aabb`、physical/eligible true、Gazebo collision null。

- [ ] **Step 4: 写 resolver candidate collection RED test**

```python
def test_catalog_candidates_exclude_surrogate_by_construction():
    catalog = load_workpiece_catalog(CATALOG_PATH)
    ids = tuple(
        p.workpiece_id
        for p in catalog.spec_resolver_candidates(class_id=0, class_name="mcb", family="mcb")
    )
    assert ids == ("chint_nxb63_2p",)
```

- [ ] **Step 5: 运行 RED**

```bash
python3 -m pytest src/vision/test/test_workpiece_profile.py -q
```

Expected: FAIL because YAML loader/serializers/config do not exist。

- [ ] **Step 6: 最小 GREEN 实现 unique-key loader 和 metadata serializers**

实现基于 `yaml.SafeLoader` 的 mapping constructor，在同一 mapping 内发现重复 key 时抛稳定错误；禁止先 `safe_load()` 后才检查，因为重复值已经丢失。

Catalog 文件精确包含：

1. `dg_mcb_2p_dataset_static` — class 0、surrogate、ineligible、raw null、semantic `0.070/0.036/0.082`、axis `y/x/z`、collision `main_collision`。
2. `chint_nxb63_2p` — class 0、physical、eligible、核验过的 NXB raw/semantic mapping。
3. `chint_cjx2` — class 1 `contactor`、physical、eligible、STL AABB provenance、collision null。
4. `chint_sak25` — class 2 `terminal`、physical、eligible、STL AABB provenance、collision null。

所有 profile 的 `manufacturer_nominal_dimensions_m` 保持 null。`pose_modes` 和 `grasp` 允许空 mapping；不得臆造厂家电气额定值。

`profile_identity_metadata()` 返回新 metadata 的 `workpiece` mapping；`profile_geometry_metadata()` 返回四个几何概念，保留 null，不丢 provenance 边界。

- [ ] **Step 7: 显式声明 YAML/NumPy package dependencies**

在 `package.xml` 增加：

```xml
<exec_depend>python3-yaml</exec_depend>
<exec_depend>python3-numpy</exec_depend>
```

`setup.py` 已通过 `glob('config/*.yaml')` 安装 Catalog，不增加新的 data_files 分支。

- [ ] **Step 8: GREEN、安装布局和 XML regression**

```bash
python3 -m pytest src/vision/test/test_workpiece_profile.py -q
xmllint --noout src/vision/package.xml
python3 src/vision/setup.py --name
```

Expected: tests PASS、XML valid、package name `vision`。

- [ ] **Step 9: Commit**

```bash
git add \
  src/vision/vision/workpiece_profile.py \
  src/vision/test/test_workpiece_profile.py \
  src/vision/config/workpiece_catalog.yaml \
  src/vision/package.xml
git commit -m "feat: add phase one workpiece catalog"
```

---

### Task 3: Depth normalization、OBB mask、erosion 与 robust filtering

**Files:**
- Create: `src/vision/vision/workpiece_measurement.py`
- Create: `src/vision/test/test_workpiece_measurement_depth.py`

**Interfaces:**
- Consumes: 2D NumPy-compatible depth image、`16UC1|32FC1`、`OrientedBox`、`MeasurementConfig`。
- Produces: `depth_to_metres()`、`build_eroded_obb_mask()`、`select_robust_depth_samples()` and `DepthSampleResult`。

- [ ] **Step 1: 写 encoding/dtype RED tests**

```python
def test_16uc1_converts_millimetres_to_metres():
    depth = np.array([[0, 1000], [2500, 65535]], dtype=np.uint16)
    actual = depth_to_metres(depth, "16UC1")
    assert actual.dtype == np.float32
    np.testing.assert_allclose(actual, [[0.0, 1.0], [2.5, 65.535]], atol=1e-6)


def test_32fc1_returns_independent_metres_copy():
    depth = np.array([[0.5, 1.25]], dtype=np.float32)
    actual = depth_to_metres(depth, "32FC1")
    assert actual is not depth
    np.testing.assert_array_equal(actual, depth)


@pytest.mark.parametrize(
    ("array", "encoding"),
    [
        (np.ones((2, 2), dtype=np.float32), "16UC1"),
        (np.ones((2, 2), dtype=np.uint16), "32FC1"),
    ],
)
def test_encoding_dtype_mismatch_is_rejected(array, encoding):
    with pytest.raises(ValueError, match="DEPTH_DTYPE_MISMATCH"):
        depth_to_metres(array, encoding)
```

另测 unsupported encoding 和非二维输入。

- [ ] **Step 2: 运行 RED**

```bash
python3 -m pytest src/vision/test/test_workpiece_measurement_depth.py -q
```

Expected: collection FAIL，measurement 模块不存在。

- [ ] **Step 3: 最小 GREEN 实现 conversion/types**

实现 `CameraIntrinsics`、`OrientedBox`、`MeasurementConfig`、`MeasurementResult` 的输入校验，以及 `depth_to_metres()`。此步不实现完整 measurement。

- [ ] **Step 4: 运行 encoding GREEN**

Run the depth test file。Expected: encoding tests PASS；尚未写 mask tests。

- [ ] **Step 5: 写 rotated OBB mask 与 erosion RED tests**

```python
def test_mask_contains_rotated_obb_interior_not_bounding_box_corner():
    obb = OrientedBox(10.0, 10.0, 12.0, 4.0, math.pi / 4.0)
    mask = build_eroded_obb_mask((21, 21), obb, erosion_pixels=0)
    assert mask[10, 10]
    assert not mask[5, 5]


def test_erosion_reduces_mask_area():
    obb = OrientedBox(10.0, 10.0, 12.0, 8.0, 0.0)
    outer = build_eroded_obb_mask((21, 21), obb, erosion_pixels=0)
    inner = build_eroded_obb_mask((21, 21), obb, erosion_pixels=2)
    assert np.count_nonzero(inner) < np.count_nonzero(outer)


def test_excessive_erosion_fails_closed():
    obb = OrientedBox(5.0, 5.0, 4.0, 2.0, 0.0)
    with pytest.raises(ValueError, match="ERODED_OBB_MASK_EMPTY"):
        build_eroded_obb_mask((11, 11), obb, erosion_pixels=3)
```

- [ ] **Step 6: 运行 mask RED**

Expected: FAIL because `build_eroded_obb_mask` is absent。

- [ ] **Step 7: 最小 GREEN 实现 polygon mask/erosion**

使用 OBB center/axes 计算四角点、`cv2.fillConvexPoly` 填充、`cv2.erode` 侵蚀。禁止使用 axis-aligned rectangle 代替 OBB。验证坐标有限、边长正数、erosion 非负、image shape 正数。

- [ ] **Step 8: 写 invalid depth、outlier 和 valid fraction RED tests**

通过公开 `select_robust_depth_samples()` 写行为 tests，不测试 private helper：

```python
def test_nan_inf_zero_and_extreme_outlier_are_rejected():
    depth = constant_target_depth(1.0)
    depth[8, 8] = np.nan
    depth[8, 9] = np.inf
    depth[9, 8] = 0.0
    depth[9, 9] = 4.5
    depth_m = depth_to_metres(depth, "32FC1")
    mask = build_eroded_obb_mask(depth.shape, target_obb(), erosion_pixels=1)
    result = select_robust_depth_samples(depth_m, mask, MeasurementConfig())
    assert result.valid
    assert result.filtered_depth_count < result.sampled_pixel_count
    assert result.median_depth_z_m == pytest.approx(1.0)


def test_insufficient_valid_depth_fraction_fails_closed():
    depth = np.full((40, 40), np.nan, dtype=np.float32)
    depth[18:20, 18:20] = 1.0
    depth_m = depth_to_metres(depth, "32FC1")
    mask = build_eroded_obb_mask(depth.shape, target_obb(), erosion_pixels=1)
    result = select_robust_depth_samples(depth_m, mask, MeasurementConfig())
    assert result.valid is False
    assert result.failure_reason == "INSUFFICIENT_VALID_DEPTH_FRACTION"
    assert result.filtered_depth_count == 0
    assert result.median_depth_z_m is None
```

- [ ] **Step 9: 运行 robust RED**

Expected: FAIL because `select_robust_depth_samples()` 尚未实现。

- [ ] **Step 10: 实现最小 robust sample pipeline**

实现 robust sample result：

- `valid_depth_fraction` 在 outlier rejection 前计算。
- valid = finite、`> 0`、在 configured min/max 内。
- median/MAD；MAD 为零时使用 `zero_mad_tolerance_m`。
- `retained_depth_fraction = filtered_count / valid_count`。
- minimum valid fraction、minimum points、minimum retained fraction 任一失败即返回 invalid result，所有物理输出为 None。
- stable failure reasons。
- valid result 返回过滤后 pixel coordinates/depth arrays；invalid result 返回相同 dtype 的空 arrays。

Task 3 不实现 `measure_workpiece_rgbd()`、distance、extent 或任何临时伪造 MeasurementResult；这些行为首次在 Task 4 的 RED 后实现。

- [ ] **Step 11: GREEN 与现有 visibility regression**

```bash
python3 -m pytest src/vision/test/test_workpiece_measurement_depth.py -q
python3 -m pytest src/vision/test/test_mcb_synthetic_visibility.py -q
```

Expected: all PASS。

- [ ] **Step 12: Commit**

```bash
git add \
  src/vision/vision/workpiece_measurement.py \
  src/vision/test/test_workpiece_measurement_depth.py
git commit -m "feat: add robust workpiece depth sampling"
```

---

### Task 4: Pinhole backprojection、camera range 与 planar size

**Files:**
- Modify: `src/vision/vision/workpiece_measurement.py`
- Create: `src/vision/test/test_workpiece_measurement_geometry.py`
- Test: `src/vision/test/test_workpiece_measurement_depth.py`

**Interfaces:**
- Consumes: Task 3 filtered `(u,v,Z)` samples、`CameraIntrinsics`、OBB direction。
- Produces: `backproject_pixels()` and complete valid `measure_workpiece_rgbd()` result。

- [ ] **Step 1: 写 pinhole backprojection RED test**

```python
def test_backprojection_uses_fx_fy_cx_cy():
    camera = CameraIntrinsics(
        fx=500.0, fy=400.0, cx=320.0, cy=240.0,
        width=640, height=480, camera_frame="camera",
    )
    points = backproject_pixels(
        np.array([420.0]), np.array([440.0]), np.array([2.0]), camera
    )
    np.testing.assert_allclose(points, [[0.4, 1.0, 2.0]], atol=1e-12)
```

- [ ] **Step 2: RED 验证**

```bash
python3 -m pytest \
  src/vision/test/test_workpiece_measurement_geometry.py::test_backprojection_uses_fx_fy_cx_cy -q
```

Expected: FAIL because `backproject_pixels` is absent。

- [ ] **Step 3: 最小 GREEN backprojection**

向量化实现：

```python
x = (u - intrinsics.cx) * depth_m / intrinsics.fx
y = (v - intrinsics.cy) * depth_m / intrinsics.fy
points = np.column_stack((x, y, depth_m))
```

输入 shape mismatch 或 nonfinite 时拒绝。

- [ ] **Step 4: 写已知 Z 和 off-axis range RED tests**

```python
def test_centered_constant_depth_recovers_camera_distance():
    result = measure_constant_rectangle(
        z_m=1.25,
        center_u=320.0,
        center_v=240.0,
    )
    assert result.valid
    assert result.median_depth_z_m == pytest.approx(1.25, abs=1e-6)
    assert result.distance_camera_m == pytest.approx(1.25, abs=1e-3)


def test_distance_is_euclidean_range_not_only_z():
    result = measure_small_off_axis_patch(center_u=420.0, z_m=2.0)
    expected = math.sqrt(0.4 ** 2 + 2.0 ** 2)
    assert result.distance_camera_m == pytest.approx(expected, abs=0.01)
    assert result.median_depth_z_m == pytest.approx(2.0, abs=1e-6)
```

- [ ] **Step 5: 写已知 pixel span 的 physical size RED tests**

构造 fronto-parallel rectangle：`fx=fy=500 px`、`Z=1.0 m`、long span `50 px`、short span `20 px`，理论尺寸 `0.100 m × 0.040 m`。将 OBB 内部全部填为 1 m，背景为 0：

```python
def test_known_pixel_span_recovers_metric_planar_size():
    result = measure_known_rectangle(
        fx=500.0,
        fy=500.0,
        z_m=1.0,
        long_side_px=50.0,
        short_side_px=20.0,
        angle_rad=0.0,
        erosion_pixels=0,
        lower_percentile=0.0,
        upper_percentile=100.0,
    )
    assert result.valid
    assert result.long_side_m == pytest.approx(0.100, abs=0.003)
    assert result.short_side_m == pytest.approx(0.040, abs=0.003)
    assert result.height_m is None
    assert result.estimate_quality == "rgbd_planar_estimate"
```

另写 `angle_rad=pi/4`、`fx != fy` 的 rotated rectangle，验证不是直接用 `pixel_span * Z / fx` 同时计算两轴。

- [ ] **Step 6: 写 fail-closed plane geometry RED tests**

覆盖：

- point count 足够但 plane residual 超阈值。
- extent 退化为零。
- extent 超出 configured min/max。
- invalid result 的 distance/long/short/height 全为 None。
- height 在所有 valid 单视角结果中仍为 None。

- [ ] **Step 7: 运行完整 geometry RED**

```bash
python3 -m pytest src/vision/test/test_workpiece_measurement_geometry.py -q
```

Expected: distance/size assertions FAIL，证明 tests 能捕获尚未实现的物理计算。

- [ ] **Step 8: 最小 GREEN 实现 distance 和 planar extent**

算法固定为：

1. 对 filtered samples 调用 pinhole backprojection。
2. `median_depth_z_m = median(Z)`。
3. `distance_camera_m = median(norm(points_camera, axis=1))`。
4. 用 centered 3D points 的 SVD 拟合可见表面平面；计算 point-to-plane residual percentile，超过 `maximum_plane_residual_m` fail closed。
5. 从 OBB image long direction 构造 camera normalized tangent `(cos(theta)/fx, sin(theta)/fy, 0)`。
6. 将 tangent 投影到 fitted plane 并归一化；short axis 用 plane normal cross long axis，方向符号只用于稳定性，不影响 extent。
7. 将 points 投影到 long/short axes；extent 为 configured high percentile - low percentile。
8. 对 extent 排序，输出 long >= short；验证 finite 和 configured range。
9. `height_m=None`，不从 depth spread 或 Catalog 填充。

- [ ] **Step 9: GREEN 与 legacy depth geometry regression**

```bash
python3 -m pytest \
  src/vision/test/test_workpiece_measurement_depth.py \
  src/vision/test/test_workpiece_measurement_geometry.py \
  src/vision/test/test_mcb_depth_geometry.py \
  src/vision/test/test_mcb_synthetic_visibility.py -q
```

Expected: all PASS。

- [ ] **Step 10: Commit**

```bash
git add \
  src/vision/vision/workpiece_measurement.py \
  src/vision/test/test_workpiece_measurement_geometry.py
git commit -m "feat: add rgbd planar workpiece measurement"
```

---

### Task 5: Physical-product-only Geometry Spec Resolver

**Files:**
- Create: `src/vision/vision/workpiece_spec_resolver.py`
- Create: `src/vision/test/test_workpiece_spec_resolver.py`

**Interfaces:**
- Consumes: valid `MeasurementResult`、`WorkpieceCatalog`、detector class identity、`ResolverConfig`。
- Produces: deterministic `SpecResolutionResult` with status `match|ambiguous|no_match`。

- [ ] **Step 1: 写 unique/no_match RED tests**

```python
def test_unique_geometry_match_returns_physical_product():
    result = resolve_workpiece_spec(
        class_id=0,
        class_name="mcb",
        family="mcb",
        measurement=valid_measurement(long_side_m=0.075, short_side_m=0.036),
        catalog=phase_one_catalog(),
        config=tolerance(absolute_m=0.006, relative=0.05),
    )
    assert result.status == "match"
    assert result.candidate == "chint_nxb63_2p"
    assert result.compared_dimensions == ("length", "width")


def test_outside_tolerance_returns_no_match():
    result = resolve_workpiece_spec(
        class_id=0,
        measurement=valid_measurement(long_side_m=0.150, short_side_m=0.100),
        catalog=phase_one_catalog(),
        config=tolerance(absolute_m=0.002, relative=0.01),
    )
    assert result.status == "no_match"
    assert result.candidate is None
    assert result.reason == "NO_GEOMETRY_MATCH"
```

- [ ] **Step 2: RED 验证**

```bash
python3 -m pytest src/vision/test/test_workpiece_spec_resolver.py -q
```

Expected: collection FAIL，resolver 模块不存在。

- [ ] **Step 3: 写 surrogate exclusion 与 class mismatch RED tests**

```python
def test_exact_surrogate_geometry_never_enters_real_spec_resolution():
    result = resolve_workpiece_spec(
        class_id=0,
        measurement=valid_measurement(long_side_m=0.070, short_side_m=0.036),
        catalog=phase_one_catalog(),
        config=tolerance(absolute_m=0.010, relative=0.20),
    )
    all_ids = {item.workpiece_id for item in result.ambiguous_candidates}
    assert result.candidate != "dg_mcb_2p_dataset_static"
    assert "dg_mcb_2p_dataset_static" not in all_ids


def test_class_mismatch_returns_no_match():
    result = resolve_workpiece_spec(
        class_id=3,
        measurement=valid_measurement(long_side_m=0.075, short_side_m=0.036),
        catalog=phase_one_catalog(),
        config=default_tolerance(),
    )
    assert result.status == "no_match"
    assert result.reason == "NO_ELIGIBLE_CANDIDATES"
```

该 surrogate test 还要用仅包含 surrogate 的 Catalog 重复一次，期望 no_match，防止 candidate presentation 偶然隐藏但内部仍参与评分。

- [ ] **Step 4: 写 ambiguous 与 tolerance boundary RED tests**

创建两个同 class/family 的 physical profiles，尺寸差小于 ambiguity margin：

```python
def test_nearby_physical_products_return_ambiguous():
    result = resolve_workpiece_spec(...)
    assert result.status == "ambiguous"
    assert result.candidate is None
    assert tuple(c.workpiece_id for c in result.ambiguous_candidates) == (
        "candidate_a", "candidate_b"
    )


def test_error_equal_to_tolerance_is_inclusive():
    result = resolve_one_dimension(
        measured=0.080,
        nominal=0.075,
        absolute_tolerance=0.005,
        relative_tolerance=0.0,
    )
    assert result.status == "match"


def test_error_above_tolerance_is_rejected():
    result = resolve_one_dimension(
        measured=0.0800001,
        nominal=0.075,
        absolute_tolerance=0.005,
        relative_tolerance=0.0,
    )
    assert result.status == "no_match"
```

再测 invalid MeasurementResult 直接 `no_match / INVALID_MEASUREMENT`，且 resolver 不读取其 numeric fields。

- [ ] **Step 5: 运行行为 RED**

Expected: FAIL because filtering/scoring/status logic absent。

- [ ] **Step 6: 最小 GREEN 实现 resolver**

实现规则：

1. 调用 `catalog.spec_resolver_candidates()`，该 API 已双重过滤 physical + eligible；resolver 再 assert/filter 一次形成 defense in depth。
2. invalid measurement 立即 no_match。
3. 只比较 `length` 和 `width`；height None 不补值。
4. `allowed = max(absolute, relative * nominal)`；allowed 必须 finite positive 或明确允许其中一项为零但两项不能同时为零。
5. `normalized_error = abs(measured - nominal) / allowed`；`<= 1.0` 为通过。
6. geometry error = participating normalized errors 的 RMS。
7. confidence = `max(0.0, min(1.0, 1.0 - geometry_error))`。
8. 候选按 `(geometry_error, workpiece_id)` 稳定排序。
9. 两个最佳候选 confidence 差 `<= ambiguity_margin` 时 ambiguous；否则最佳 match。
10. ambiguous 时 `candidate=None`，不得强猜。

- [ ] **Step 7: GREEN 与 Profile regression**

```bash
python3 -m pytest \
  src/vision/test/test_workpiece_spec_resolver.py \
  src/vision/test/test_workpiece_profile.py -q
```

Expected: all PASS。

- [ ] **Step 8: Commit**

```bash
git add \
  src/vision/vision/workpiece_spec_resolver.py \
  src/vision/test/test_workpiece_spec_resolver.py
git commit -m "feat: add physical workpiece spec resolver"
```

---

### Task 6: Schema v2 additive Workpiece Metadata

**Files:**
- Modify: `src/vision/vision/mcb_synthetic/generator_node.py`
- Modify: `src/vision/test/test_mcb_synthetic_generator.py`
- Test: `src/vision/test/test_workpiece_profile.py`

**Interfaces:**
- Consumes: existing `build_sample_metadata()` arguments plus optional `workpiece_profile: WorkpieceProfile | None = None`。
- Produces: unchanged legacy metadata when profile omitted；additive `workpiece`、`nominal_geometry`、`measurement_ground_truth`、`specification` when supplied。

- [ ] **Step 1: 写 legacy call compatibility RED/characterization test**

先冻结现状：调用 `build_sample_metadata()` 不传 Profile，断言：

```python
assert metadata["schema_version"] == 2
assert metadata["model_geometry"] == existing_model_geometry
assert metadata["ground_truth_measurement"] == existing_truth
assert "workpiece" not in metadata
assert "nominal_geometry" not in metadata
assert "measurement_ground_truth" not in metadata
```

该 characterization 应立即 PASS；它不是新 production behavior 的 RED，而是改签名前的兼容护栏。

- [ ] **Step 2: 写 additive metadata RED test**

```python
def test_schema_v2_adds_profile_metadata_without_replacing_legacy_fields():
    profile = phase_one_catalog().get("dg_mcb_2p_dataset_static")
    metadata = build_metadata_fixture(workpiece_profile=profile)
    assert metadata["schema_version"] == 2
    assert metadata["workpiece"] == {
        "workpiece_id": "dg_mcb_2p_dataset_static",
        "class_id": 0,
        "class_name": "mcb",
        "family": "mcb",
        "manufacturer": None,
        "model_variant": "dg_mcb_2p_dataset_static",
        "profile_role": "simulation_surrogate",
    }
    assert metadata["nominal_geometry"]["raw_cad_bbox_m"] is None
    assert metadata["nominal_geometry"]["semantic_axis_mapping"] == {
        "length": "y", "width": "x", "height": "z"
    }
    assert metadata["measurement_ground_truth"]["source"] == "gazebo_truth"
    assert metadata["measurement_ground_truth"]["distance_camera_m"] == \
        metadata["ground_truth_measurement"]["distance_camera_m"]
    assert metadata["specification"]["pole_count"] == 2
    assert metadata["model_geometry"] == existing_model_geometry
    assert metadata["ground_truth_measurement"] == existing_truth
```

- [ ] **Step 3: 运行 RED**

```bash
python3 -m pytest \
  src/vision/test/test_mcb_synthetic_generator.py::TestSampleAdmission -q
```

Expected: 新增 test FAIL with unexpected keyword `workpiece_profile` 或缺新增字段；同 class 的既有 tests 继续 PASS。

- [ ] **Step 4: 最小 GREEN metadata extension**

给 `build_sample_metadata()` 增加末尾 keyword-only optional 参数，保持既有调用签名和字段。只有 Profile 非 None 时：

- 调用 `profile_identity_metadata()`。
- 调用 `profile_geometry_metadata()`。
- 从已经提供的 `ground_truth_measurement`、`entity_pose_world`、`ground_truth_axes_world`、`projection` 复制构造 `measurement_ground_truth`；不重复计算，不改变 legacy values。
- 深复制 `specification` 为 JSON-safe mapping。
- 继续调用 `ensure_json_finite()`；null 合法。

不要在此 Task 修改 generator run/model selection/label。

- [ ] **Step 5: GREEN 与 schema regressions**

```bash
python3 -m pytest \
  src/vision/test/test_mcb_synthetic_generator.py \
  src/vision/test/test_mcb_synthetic_dataset_writer.py \
  src/vision/test/test_mcb_synthetic_dataset_writer_v3.py \
  src/vision/test/test_mcb_synthetic_manifest_semantics.py \
  src/vision/test/test_mcb_synthetic_audit_v3.py -q
```

Expected: all PASS；schema version remains 2。

- [ ] **Step 6: Commit**

```bash
git add \
  src/vision/vision/mcb_synthetic/generator_node.py \
  src/vision/test/test_mcb_synthetic_generator.py
git commit -m "feat: extend mcb metadata with workpiece profile"
```

---

### Task 7: Matrix80 Generator 固定 Legacy Profile 最小接入

**Files:**
- Modify: `src/vision/vision/mcb_synthetic/generator_node.py`
- Modify: `src/vision/test/test_mcb_synthetic_generator.py`
- Modify: `src/vision/test/test_mcb_synthetic_static_model.py`
- Test: `src/vision/test/test_mcb_synthetic_scene_entity_gate.py`
- Test: `src/vision/test/test_mcb_synthetic_gazebo_client.py`

**Interfaces:**
- Consumes: installed/source `workpiece_catalog.yaml` and authoritative `main_collision` geometry。
- Produces: internal `load_matrix80_workpiece_profile(catalog_path) -> WorkpieceProfile` and existing generator behavior with Profile-derived class ID/metadata。

- [ ] **Step 1: 写固定 binding RED tests**

在 pure-testable module scope 增加期望 API 的 tests：

```python
def test_matrix80_profile_binding_is_fixed_to_legacy_surrogate():
    profile = load_matrix80_workpiece_profile(CATALOG_PATH)
    assert profile.workpiece_id == "dg_mcb_2p_dataset_static"
    assert profile.profile_role == "simulation_surrogate"
    assert profile.spec_resolver_eligible is False
    assert profile.class_id == 0
    assert profile.gazebo.model == "dg_mcb_2p_dataset_static"
    assert profile.gazebo.collision == "main_collision"


def test_matrix80_binding_rejects_physical_product_substitution(tmp_path):
    altered = catalog_with_legacy_id_pointing_to_chint_product(tmp_path)
    with pytest.raises(GenerationError, match="MATRIX80_PROFILE_INCOMPATIBLE"):
        load_matrix80_workpiece_profile(altered)
```

- [ ] **Step 2: 写 geometry consistency RED test**

扩展 `test_mcb_synthetic_static_model.py`：

```python
def test_legacy_profile_dimensions_equal_authoritative_collision():
    profile = load_workpiece_catalog(CATALOG_PATH).get("dg_mcb_2p_dataset_static")
    geometry = load_box_geometry(DATASET_STATIC_SDF, "main_collision")
    assert geometry.size_m == pytest.approx((0.036, 0.070, 0.082))
    semantic = profile.geometry.semantic_dimensions_m
    assert (semantic.width, semantic.length, semantic.height) == \
        pytest.approx(geometry.size_m)
```

该 test 防止 Matrix80 geometry 通过 Catalog 漂移。

- [ ] **Step 3: 运行 RED**

```bash
python3 -m pytest \
  src/vision/test/test_mcb_synthetic_generator.py \
  src/vision/test/test_mcb_synthetic_static_model.py -q
```

Expected: FAIL because binding loader is absent。

- [ ] **Step 4: 最小 GREEN binding loader**

在 `generator_node.py` module scope：

```python
MATRIX80_WORKPIECE_ID = "dg_mcb_2p_dataset_static"
```

`load_matrix80_workpiece_profile()` 必须验证：

- exact ID/model/collision。
- class 0 / name mcb / family mcb。
- surrogate / ineligible。
- semantic mapping `length=y,width=x,height=z`。
- semantic values `0.070/0.036/0.082`。

在 `run()` 中从 `get_package_share_directory('vision')/config/workpiece_catalog.yaml` 加载一次 Profile；模型路径仍从 `conveyor_belt_sim/models/dg_mcb_2p_dataset_static/model.sdf` 构造。加载 SDF geometry 后再次比较 Profile semantic values，mismatch fail closed。

- [ ] **Step 5: 将 class ID 和 metadata 接入 positive path**

最小改动：

- `_make_positive_sample(..., workpiece_profile)` 新增显式参数。
- `serialize_yolo_obb(workpiece_profile.class_id, ...)`，binding validation 保证仍为 0。
- `build_sample_metadata(..., workpiece_profile=workpiece_profile)`。
- hard-negative path 不添加虚假 workpiece。

不得修改 `SamplePlan`、`build_trial_plans()`、sample ID、seed、manifest record 或 writer。

- [ ] **Step 6: GREEN targeted generator/safety tests**

```bash
python3 -m pytest \
  src/vision/test/test_mcb_synthetic_generator.py \
  src/vision/test/test_mcb_synthetic_static_model.py \
  src/vision/test/test_mcb_synthetic_scene_entity_gate.py \
  src/vision/test/test_mcb_synthetic_gazebo_client.py \
  src/vision/test/test_mcb_synthetic_labels.py -q
```

Expected: all PASS；尤其 Gazebo whitelist tests 不变。

- [ ] **Step 7: Matrix80 deterministic regression**

```bash
python3 -m pytest \
  src/vision/test/test_mcb_v3_matrix80_selection.py \
  src/vision/test/test_mcb_v3_matrix80_runner.py \
  src/vision/test/test_mcb_v3_matrix80_checker.py \
  src/vision/test/test_mcb_v3_matrix80_reliability.py \
  src/vision/test/test_mcb_v3_matrix16_runner.py -q
```

Expected: all PASS without regenerating datasets。

- [ ] **Step 8: 静态证明 planning/manifest 未变**

```bash
git diff a92f6a67b638769eb39c5bb15952ffe5c309d69c -- \
  src/vision/vision/mcb_synthetic/planning.py \
  src/vision/vision/mcb_synthetic/dataset_writer.py \
  src/vision/vision/mcb_synthetic/matrix80_check.py \
  src/vision/config/mcb_synthetic_matrix80.yaml
```

Expected: no output。

- [ ] **Step 9: Commit**

```bash
git add \
  src/vision/vision/mcb_synthetic/generator_node.py \
  src/vision/test/test_mcb_synthetic_generator.py \
  src/vision/test/test_mcb_synthetic_static_model.py
git commit -m "feat: bind matrix80 generator to legacy profile"
```

---

### Task 8: Full Regression、Build 与 Verification Record

**Files:**
- Create: `docs/superpowers/verification/2026-08-07-workpiece-profile-measurement-spec-resolution.md`
- Do not modify: production code or Matrix80 data。

**Interfaces:**
- Consumes: completed Task 1–7 tree。
- Produces: fresh verification evidence and one documentation-only commit。

- [ ] **Step 1: 对 Design Spec 做逐条实现 coverage audit**

在 verification record 中建立 checklist，逐条映射：

- Profile/Catalog。
- dual independent MCB identities。
- role/eligibility。
- three CHINT physical profiles。
- raw/semantic/manufacturer geometry provenance。
- depth encodings/filter/mask/erosion。
- backprojection/distance/planar size/height None。
- resolver unique/ambiguous/no_match/surrogate exclusion。
- schema v2 additions。
- generator binding。
- Matrix80/safety regression。
- Phase 2 exclusions and collision qualification limitation。

任何缺口必须回到相应 Task 先补 RED/GREEN commit，不能在 verification record 中写“以后补”。

- [ ] **Step 2: Fresh Python syntax verification**

```bash
python3 -m py_compile \
  src/vision/vision/workpiece_profile.py \
  src/vision/vision/workpiece_measurement.py \
  src/vision/vision/workpiece_spec_resolver.py \
  src/vision/vision/mcb_synthetic/generator_node.py
```

Expected: exit 0, no output。

- [ ] **Step 3: Fresh focused new-feature tests**

```bash
python3 -m pytest \
  src/vision/test/test_workpiece_profile.py \
  src/vision/test/test_workpiece_measurement_depth.py \
  src/vision/test/test_workpiece_measurement_geometry.py \
  src/vision/test/test_workpiece_spec_resolver.py -q
```

Expected: zero failures。

- [ ] **Step 4: Fresh complete MCB synthetic regression**

```bash
python3 -m pytest src/vision/test/test_mcb_synthetic_*.py -q
```

Expected: zero failures。若 shell glob 顺序隐藏 collection 问题，再运行完整 `src/vision/test` suite。

- [ ] **Step 5: Fresh complete vision test suite**

```bash
python3 -m pytest src/vision/test -q
```

Expected: zero failures。不得用 focused tests 推断完整 suite 成功。

- [ ] **Step 6: Fresh Matrix80 safety invariants**

```bash
git diff a92f6a67b638769eb39c5bb15952ffe5c309d69c -- \
  src/vision/vision/mcb_synthetic/planning.py \
  src/vision/vision/mcb_synthetic/dataset_writer.py \
  src/vision/vision/mcb_synthetic/matrix80_check.py \
  src/vision/config/mcb_synthetic_matrix80.yaml
```

Expected: no output。

确认没有命令读取或写入正式 Matrix80 dataset path；测试只能使用 fixture/temp directory。

- [ ] **Step 7: Fresh diff hygiene**

```bash
git diff --check a92f6a67b638769eb39c5bb15952ffe5c309d69c..HEAD
git status -sb
```

Expected: diff check exit 0；status 只显示尚未提交的 verification record，不能有 generated dataset/build artifacts。

- [ ] **Step 8: Fresh ROS build**

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select vision --symlink-install
```

Expected: `vision` build succeeds, exit 0。记录 summary 和 warnings；不能把 warning 隐藏成通过。

- [ ] **Step 9: 写 verification record**

记录每条命令、UTC 时间、exit code、test pass count、build summary、`git diff --check` 和 `git status -sb`。明确：

- 未运行 Gazebo batch generation。
- 未修改正式 Matrix80 dataset。
- CHINT collision 仍属于 Physical Workpiece Qualification。
- Phase 2 未实现。

- [ ] **Step 10: Verification record diff check and commit**

```bash
git add docs/superpowers/verification/2026-08-07-workpiece-profile-measurement-spec-resolution.md
git diff --cached --check
git commit -m "docs: verify workpiece measurement phase one"
```

- [ ] **Step 11: Post-commit final evidence**

```bash
git log --oneline -10
git diff --check
git status -sb
```

Expected: clean named branch and a contiguous series of independently reviewable commits。

---

## Commit Sequence

计划产生以下八个独立提交：

1. `feat: add validated workpiece profile model`
2. `feat: add phase one workpiece catalog`
3. `feat: add robust workpiece depth sampling`
4. `feat: add rgbd planar workpiece measurement`
5. `feat: add physical workpiece spec resolver`
6. `feat: extend mcb metadata with workpiece profile`
7. `feat: bind matrix80 generator to legacy profile`
8. `docs: verify workpiece measurement phase one`

每个 production commit 之前必须保存对应 RED 命令和预期失败原因；若 test 第一次运行即通过，必须修正 test 使其能证明新行为缺失，再进入 GREEN。

## Scope Guardrails During Execution

出现以下情况必须停止相应 Task 并回到 Design/用户确认，而不是自行扩展：

- 需要修改 Matrix80 planning、quota、sample IDs、writer manifest 或 checker 才能继续。
- 需要扩大 `GazeboDatasetClient` 可删除实体集合。
- 需要把 `dg_mcb_2p_dataset_static` 标记为真实厂家型号或 eligible candidate。
- 需要给 CHINT physical Profile 填写无 datasheet 证据的厂家 nominal dimensions。
- 需要为真实 CHINT 模型添加 collision、mass 或 inertia。
- 需要增加 ROS inference node、多目标 generator 或多类 dataset writer/audit。
- 单视角数据不足却需要输出非 null height 才能让测试通过。

这些情况分别属于兼容性破坏或 Phase 2/Physical Workpiece Qualification，不属于本实施计划。
