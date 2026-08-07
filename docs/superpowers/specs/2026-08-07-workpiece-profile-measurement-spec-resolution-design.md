# 可插拔 Workpiece Profile、RGB-D 测量与规格解析 Phase 1 设计

- 日期：2026-08-07
- 状态：总体设计已批准，正式书面规格待用户审查
- 目标平台：ROS 2 Humble、Gazebo Classic、MoveIt 2、Python 3
- 适用包：`src/vision`
- 基线：`e5e2606 fix: separate scene reads from dataset safety`

## 1. 目标

本阶段把当前偏 MCB 专用的视觉数据基础逐步演化为“复杂工业环境 + 可插拔 Workpiece Profile + 多工件视觉测量体系”的通用核心，同时保持现有 MCB Matrix80 行为不变。

Phase 1 交付以下能力：

1. 通用 Workpiece Profile 与 Catalog 数据模型、校验和 YAML 加载。
2. 两个身份严格独立的 MCB Profile：当前仿真 surrogate 与真实 CHINT NXB63 2P 产品。
3. 纯 Python RGB-D 距离及平面长短边测量核心，数据不足时 fail closed。
4. 纯 Python geometry catalog matching 核心，支持唯一匹配、无匹配和歧义匹配。
5. schema v2 向后兼容的新增 metadata 字段。
6. 当前 generator 的最小 Profile 接入，不改变已验证 Matrix80 契约。

系统结构须允许未来一帧包含多个不同类别工件。Phase 1 只实现单目标测量和当前单目标 generator，但 Profile、measurement result 和 resolver API 均以“单个 observation 输入、单个 result 输出”的可组合单元设计；未来调用方可对 observation 列表逐项调用，不需要修改核心算法。

## 2. 明确不在本阶段实现的内容

- 同图真正多目标合成生成。
- 多类别大规模数据生成或 800 张正式生成。
- 泛化现有 DatasetWriter、Matrix80 checker 或 audit 的 MCB sample ID 和单类约束。
- 真机 ROS inference node。
- 细粒度外观分类网络、OCR 或厂家铭牌识别。
- 复杂灯光随机化、Gazebo 自动重启。
- 从单顶视 RGB-D 推断可靠物体高度。
- 为真实 CHINT CAD 模型添加 collision 或开展动力学、抓取资格认证。

## 3. 不可变兼容边界

以下内容在 Phase 1 中不得改变：

- Matrix80 的 seed、sample index、sample ID、quota 和确定性计划。
- Matrix80 generator 使用的 geometry：`0.036 × 0.070 × 0.082 m`。
- Matrix80 manifest 结构与已有 manifest 内容。
- 已生成 Matrix80 数据及其目录。
- Matrix80 checker、现有 audit 和 DatasetWriter 对既有 MCB 数据集的约束。
- `GazeboDatasetClient` 的数据集实体安全白名单。
- required scene entity gate 和 `SCENE_INCOMPLETE` 行为。
- 当前 generator 的 dataset target entity、resume、quarantine 和 rejection 语义。

当前 generator 必须继续绑定 `dg_mcb_2p_dataset_static`，不得切换为真实 CHINT mesh。

## 4. 已核验资产事实

### 4.1 仿真 surrogate

`dg_mcb_2p_dataset_static` 是 `dg_mcb_2p` 的静态复制，使用 primitive visual 和名为 `main_collision` 的 box collision：

```text
x = 0.036 m
y = 0.070 m
z = 0.082 m
```

仓库证据只能证明它是 legacy MCB simulation asset，不能证明它是某个真实商品型号。

### 4.2 CHINT NXB63 2P CAD

`dg_real_chint_nxb63_2p` 的 visual mesh 与 `CHINT_NXB63_2P.stl` SHA-256 完全一致。由 STL 全部顶点计算的 AABB 为：

```text
x = 0.0810000000 m
y = 0.0749568621 m
z = 0.0358000082 m
```

这些数值是 CAD mesh 顶点 AABB 测量值，不是厂家规格书尺寸。语义轴定义为：

```text
length = CAD y = 0.0749568621 m
width  = CAD z = 0.0358000082 m
height = CAD x = 0.0810000000 m
```

### 4.3 Physical Workpiece Qualification 限制

当前三个真实 CHINT Gazebo 模型：

- `dg_real_chint_nxb63_2p`
- `dg_real_chint_cjx2`
- `dg_real_chint_sak25`

只有 static visual mesh，没有 collision。该限制不阻塞 Phase 1 的 Profile、measurement 或 resolver，但它们在增加经过核验的 collision、质量、惯量、接触参数和动力学测试前，不得宣称适用于传送带动力学、Gazebo 碰撞或 UR5e 抓取。上述工作属于未来 Physical Workpiece Qualification。

## 5. 架构

采用兼容适配层方案：新增通用核心，现有 MCB generator 只做最小接入。

### 5.1 模块边界

计划新增以下模块；最终实施计划可根据现有包命名规范微调文件名，但职责不得合并回 `generator_node.py`：

- `vision/workpiece_profile.py`
  - immutable Profile 数据模型。
  - Profile 与 Catalog 校验。
  - YAML Catalog 加载。
  - class ID/name/family 映射一致性检查。
- `vision/workpiece_measurement.py`
  - `16UC1`、`32FC1` 深度转换。
  - OBB 内部 mask 与 erosion。
  - 有效深度和离群点过滤。
  - 针孔反投影。
  - 距离和平面长短边估计。
  - 测量结果、质量和失败原因。
- `vision/workpiece_spec_resolver.py`
  - eligible candidate 过滤。
  - class/family 过滤。
  - 几何误差、容差和评分。
  - unique、ambiguous、no_match 结果。
- `config/workpiece_catalog.yaml`
  - Profile 数据，不包含算法分支。

这些核心模块不得包含 `if class_name == "mcb"` 或等价的类别特判。

### 5.2 数据流

Synthetic/Gazebo 路径：

```text
workpiece_id
  -> Catalog Profile
  -> Gazebo model + verified collision geometry
  -> truth pose + TF + CameraInfo
  -> truth projection / OBB / axes / distance
  -> schema-v2-compatible metadata additions
```

真实视觉测量路径：

```text
single YOLO OBB observation
  + aligned depth
  + CameraInfo intrinsics
  -> eroded OBB mask
  -> robust valid depth support
  -> backprojected 3D surface points
  -> distance + planar long/short dimensions + quality
  -> eligible physical-product candidates
  -> geometry catalog resolution
```

未来多目标路径仅需对 observation collection 重复执行单目标测量和解析，并保持每个 detection/result 的 identity 独立。

## 6. Workpiece Profile 与 Catalog

### 6.1 Profile 必填身份字段

每个 Profile 必须包含：

- `workpiece_id`：Catalog 内唯一、稳定、不随展示名称改变。
- `class_id`：非负整数。
- `class_name`：规范小写名称。
- `family`：规范小写产品族。
- `manufacturer`：真实产品为规范厂家名；未知时为 `null`。
- `model_variant`：Profile 所代表的资产或产品变体。
- `profile_role`：`simulation_surrogate` 或 `physical_product`。
- `spec_resolver_eligible`：布尔值。
- `geometry`：见 6.3。
- `specification`：可为空值，但必须是 mapping。
- `provenance`：几何与身份来源。

### 6.2 角色与 resolver 边界

角色约束为强校验规则：

- `simulation_surrogate`
  - 必须设置 `spec_resolver_eligible: false`。
  - 可以用于 synthetic generation、ground truth、regression 和 legacy compatibility。
  - 不得作为真实产品规格解析结果。
- `physical_product`
  - 可以设置 `spec_resolver_eligible: true`。
  - 只有具备明确产品身份和可追溯几何来源时才可参与默认 resolver。

Catalog loader 必须拒绝 `simulation_surrogate + spec_resolver_eligible: true`。Resolver 默认且在 Phase 1 中始终只读取 `spec_resolver_eligible == true` 的候选。调用方不能通过普通参数意外启用 surrogate；若未来需要专门的仿真资产解析，应建立不同用途的显式 API，而不是弱化真实产品 resolver。

### 6.3 几何字段

几何必须区分原始坐标和语义尺寸：

```yaml
geometry:
  raw_cad_bbox_m:
    x: 0.081
    y: 0.0749568621
    z: 0.0358000082
  semantic_dimensions_m:
    length: 0.0749568621
    width: 0.0358000082
    height: 0.081
  semantic_axis_mapping:
    length: y
    width: z
    height: x
  manufacturer_nominal_dimensions_m: null
```

规则：

- 所有尺寸使用 metres，所有角度使用 radians。
- 所有存在的尺寸必须是有限正数。
- `semantic_axis_mapping` 必须是 `x/y/z` 的一一映射，不能重复使用同一 raw axis。
- `semantic_dimensions_m` 必须与 mapping 指向的 raw bbox 数值一致，容许的仅是 YAML 浮点表示误差。
- `raw_cad_bbox_m` 可为 `null`，例如没有 CAD mesh 的 surrogate；此时仍必须提供经过验证的 `semantic_dimensions_m` 和对应 provenance。
- `manufacturer_nominal_dimensions_m` 在没有官方 datasheet 时必须为 `null`。
- 将来取得官方规格书后，可以新增厂家 nominal 值，但不得覆盖、改写或冒充 CAD AABB measurement。

### 6.4 Catalog 一致性

Catalog loader 必须拒绝：

- 缺少 `class_id` 或其他必填身份字段。
- 重复 `workpiece_id`。
- 非有限或小于等于零的尺寸。
- 同一个 `class_id` 映射到冲突的 `class_name`。
- 同一个 `class_name` 映射到冲突的 `class_id`。
- 同一个 class mapping 下不一致的 family。
- 非法 role/eligibility 组合。
- raw axis mapping 重复、缺失或与 semantic value 冲突。

同一 class/family 下允许多个 physical product Profile，这是规格解析的正常输入。

### 6.5 Phase 1 双 MCB Profile

当前 generator 使用的 Profile：

```yaml
dg_mcb_2p_dataset_static:
  class_id: 0
  class_name: mcb
  family: mcb
  manufacturer: null
  model_variant: dg_mcb_2p_dataset_static
  profile_role: simulation_surrogate
  spec_resolver_eligible: false
  gazebo:
    package: conveyor_belt_sim
    model: dg_mcb_2p_dataset_static
    sdf: model.sdf
    collision: main_collision
  geometry:
    raw_cad_bbox_m: null
    semantic_dimensions_m:
      length: 0.070
      width: 0.036
      height: 0.082
    semantic_axis_mapping:
      length: y
      width: x
      height: z
    manufacturer_nominal_dimensions_m: null
  specification:
    pole_count: 2
    rated_current_a: null
    rated_voltage_v: null
  provenance:
    identity_status: legacy_simulation_asset
    geometry_source: gazebo_main_collision
    derived_from: dg_mcb_2p
```

真实产品 Profile：

```yaml
chint_nxb63_2p:
  class_id: 0
  class_name: mcb
  family: mcb
  manufacturer: chint
  model_variant: nxb63_2p
  profile_role: physical_product
  spec_resolver_eligible: true
  gazebo:
    package: conveyor_belt_sim
    model: dg_real_chint_nxb63_2p
    sdf: model.sdf
    collision: null
  geometry:
    raw_cad_bbox_m:
      x: 0.081
      y: 0.0749568621
      z: 0.0358000082
    semantic_dimensions_m:
      length: 0.0749568621
      width: 0.0358000082
      height: 0.081
    semantic_axis_mapping:
      length: y
      width: z
      height: x
    manufacturer_nominal_dimensions_m: null
  specification:
    pole_count: 2
    rated_current_a: null
    rated_voltage_v: null
  provenance:
    identity_status: cad_model
    geometry_source: stl_vertex_aabb
    source_model: CHINT_NXB63_2P.step
    source_mesh: CHINT_NXB63_2P.stl
    manufacturer_datasheet_verified: false
```

两者不得通过 alias、fallback 或 inheritance 合并身份。

## 7. RGB-D Measurement 核心

### 7.1 输入

单次测量输入为：

- 一幅二维 aligned depth image。
- depth encoding：`16UC1` 或 `32FC1`。
- 相机内参 `fx/fy/cx/cy` 及图像宽高。
- 一个 OBB：中心、长短像素边、角度，或等价四角点。
- 显式质量阈值配置。

本模块不接受 YOLO 像素边长作为物理尺寸，也不依赖具体类别或 Profile。

### 7.2 深度规范化与过滤

- `16UC1` 按 `0.001 m/unit` 转换。
- `32FC1` 已以 metres 表示，不缩放。
- encoding 与数组 dtype 不匹配时拒绝。
- 拒绝 NaN、Inf、零、负值和配置范围外深度。
- 对 OBB polygon 生成内部 mask，并按配置像素数 erosion。
- erosion 后 mask 为空时 fail closed。
- `valid_depth_fraction = 有效原始深度像素数 / eroded mask 像素数`。
- 有效比例低于阈值时 fail closed。
- 对有效深度使用 median-centered MAD 过滤；MAD 退化为零时使用与 depth resolution 相适应的绝对容差。
- 过滤后点数或保留比例不足时 fail closed。

### 7.3 距离定义

`distance_camera_m` 定义为过滤后目标表面有效点到 optical camera origin 的稳健距离统计，而不是 OBB 像素尺寸换算。实现使用反投影点的 Euclidean range 中位数：

```text
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
Z = depth
range = sqrt(X^2 + Y^2 + Z^2)
distance_camera_m = median(range)
```

结果同时保留 `median_depth_z_m`，明确区分 optical-axis depth 与 camera-origin range。该定义与 synthetic truth 中 bbox center 到 camera origin 的 Euclidean distance 具有一致物理单位和接近语义，但表面测量与中心 truth 的系统差异必须由调用方和评估工具明确处理，不得宣称二者严格相等。

### 7.4 平面尺寸估计

过滤后的像素按针孔模型反投影为 camera-frame 3D 点。Phase 1 仅估计单视角可见表面的两个平面主尺度：

1. 使用 OBB 图像方向约束两个候选平面方向，避免无约束 PCA 在近方形目标上任意交换轴。
2. 将反投影点投影到两个正交平面方向。
3. 使用配置的低/高 percentile 之差估计 extent，避免单个边缘背景点控制尺寸。
4. 将较大 extent 输出为 `long_side_m`，较小 extent 输出为 `short_side_m`。

如果深度起伏、有效覆盖、点数、方向退化或 extent 合理性不满足阈值，结果必须无效。单顶视 RGB-D 不足以稳定恢复遮挡背面，因此：

```text
height_m = null
```

不得用表面 depth spread、YOLO 像素尺寸或 Catalog nominal height 填充测量 height。

### 7.5 MeasurementResult

结果至少包含：

```yaml
valid: true
failure_reason: null
valid_depth_fraction: 0.92
retained_depth_fraction: 0.89
sampled_pixel_count: 1200
valid_depth_count: 1104
filtered_depth_count: 1068
distance_camera_m: 0.82
median_depth_z_m: 0.81
long_side_m: 0.072
short_side_m: 0.036
height_m: null
estimate_quality: rgbd_planar_estimate
camera_frame: robot3_vision_camera_optical_frame
```

失败结果必须设置 `valid: false`、稳定的 `failure_reason`、可获得的质量计数，并把所有不可信的距离/尺寸字段设为 `null`。禁止返回带精确数值但标记为低质量的伪成功结果。

### 7.6 Fail-closed 条件

至少包括：

- 不支持的 encoding 或 dtype mismatch。
- 深度/CameraInfo 尺寸不一致。
- 非法相机内参。
- 非法或退化 OBB。
- erosion 后 mask 为空。
- valid depth fraction 不足。
- 离群过滤后点数或比例不足。
- 非有限输出。
- 平面方向或 extent 退化。
- 配置的最小/最大物理尺度之外。

## 8. Geometry Spec Resolver

### 8.1 输入与候选过滤

`resolve_workpiece_spec(...)` 接收：

- detector `class_id`，可选 `class_name/family`。
- 一个有效 MeasurementResult。
- Workpiece Catalog。
- 每个可测维度的绝对和相对 tolerance。
- ambiguity margin。

候选过滤顺序：

1. 只保留 `spec_resolver_eligible == true`。
2. 只保留 `profile_role == physical_product`。
3. `class_id` 必须完全一致。
4. 提供 class name/family 时也必须一致。
5. 仅使用 measurement 中实际存在且有效的维度。

simulation surrogate 在默认 resolver 中不可见，即使尺寸完全相同也不能成为 candidate、best match 或 ambiguous candidate。

### 8.2 尺寸比较

每个可用维度 `d` 的允许误差为：

```text
allowed_d = max(absolute_tolerance_d, relative_tolerance_d * nominal_d)
normalized_error_d = abs(measured_d - nominal_d) / allowed_d
```

边界 `normalized_error_d == 1` 视为容差内。任一参与维度超过容差即淘汰该候选。候选总 geometry error 是参与维度 normalized error 的均方根；score/confidence 是该 error 的单调递减、限制在 `[0,1]` 的确定性函数。

Phase 1 的 planar measurement 只有 long/short 两个尺寸，因此 resolver 比较 semantic `length/width`。`height_m == null` 时不得用 nominal height 补齐，也不得因缺 height 单独拒绝候选；结果必须记录 `compared_dimensions`，说明证据只来自二维平面几何。

### 8.3 结果状态

- `match`
  - 只有一个候选通过，或最佳候选与次佳候选的差距大于 ambiguity margin。
- `ambiguous`
  - 至少两个候选通过，且最佳与次佳的 geometry error/score 差距未超过 ambiguity margin。
  - 不输出强制 best product；可以提供排序后的 ambiguous candidates。
- `no_match`
  - 没有 eligible candidate、measurement 无效、类别不一致或所有候选超出容差。

结果至少包含 status、candidate、score/confidence、geometry error、compared dimensions、ambiguous candidates 和稳定 reason。`measurement.valid == false` 必须直接返回 no_match，不执行看似精确的产品推断。

## 9. Metadata schema 向后兼容扩展

Phase 1 保持：

```yaml
schema_version: 2
```

现有字段原样保留，包括：

- `entity_pose_world`
- `model_geometry`
- `projection`
- `ground_truth_measurement`
- `ground_truth_axes_world`
- `ground_truth_graspability`

对正样本新增可选字段：

```yaml
workpiece:
  workpiece_id: dg_mcb_2p_dataset_static
  class_id: 0
  class_name: mcb
  family: mcb
  manufacturer: null
  model_variant: dg_mcb_2p_dataset_static
  profile_role: simulation_surrogate

nominal_geometry:
  raw_cad_bbox_m: null
  semantic_dimensions_m:
    length: 0.070
    width: 0.036
    height: 0.082
  semantic_axis_mapping:
    length: y
    width: x
    height: z
  manufacturer_nominal_dimensions_m: null

measurement_ground_truth:
  source: gazebo_truth
  center_world_m: [...]
  true_pose_world: {...}
  distance_camera_m: ...
  axes_world: {...}
  obb_projection: {...}
  semantic_dimensions_m:
    length: 0.070
    width: 0.036
    height: 0.082

specification:
  pole_count: 2
  rated_current_a: null
  rated_voltage_v: null
```

兼容规则：

- 新字段只追加，不重命名或删除 schema v2 字段。
- 现有 Matrix80 checker 和 audit 不把新字段设为必填。
- hard-negative metadata 不伪造 workpiece identity；可不包含上述字段。
- `measurement_ground_truth` 是 synthetic truth，不是 RGB-D estimate。
- `nominal_geometry` 的 CAD measurement 与 manufacturer nominal 必须保持来源分离。
- 只有未来出现无法以可选字段表达的破坏性变更时才升级 schema v3。

## 10. Generator 最小接入

Phase 1 generator 只进行以下接入：

1. 以固定默认 `workpiece_id = dg_mcb_2p_dataset_static` 从 Catalog 读取 Profile。
2. 验证 Profile 的 Gazebo model/collision 与当前固定资产一致。
3. 标签 class ID 从 Profile 读取，但结果仍必须是 `0`。
4. 使用 Profile 构造新增 metadata 字段。
5. 继续从 SDF `main_collision` 读取 authoritative generation geometry；Profile semantic dimensions 必须与其一致，否则生成前 fail closed。

不得借此接入泛化 sample ID、dataset YAML、writer、audit、Matrix80 checker、quota 或调度器。Gazebo entity 名仍由安全模块控制，Profile 不得提供或覆盖可删除 entity 名称。

## 11. 测试策略

实现严格遵循 RED -> GREEN -> regression，每个逻辑完整任务独立提交。

### 11.1 Profile/Catalog

- 正常 surrogate Profile。
- 正常 physical product Profile。
- 缺 `class_id`。
- 尺寸小于等于零或非有限。
- 重复 `workpiece_id`。
- 重复或冲突 class mapping。
- surrogate 错误设置 eligible。
- raw CAD axis mapping 重复或与 semantic dimensions 不一致。
- 双 MCB Profile 保持身份独立。

### 11.2 Depth 与 measurement

- `32FC1` metres。
- `16UC1` millimetres 转 metres。
- NaN、Inf、零、负值和极端离群点。
- valid depth fraction 不足。
- erosion 后空 mask。
- 已知针孔模型和已知 Z 的距离恢复。
- 已知 `fx/fy/cx/cy/Z/pixel span` 的米制长短边恢复。
- height 始终为 null。
- 数据不足时所有不可信数值为 null。

### 11.3 Spec resolver

- 唯一匹配。
- 无匹配。
- 两个 physical product 尺寸过近时 ambiguous。
- 类别不一致不得匹配。
- tolerance 等于边界时匹配，越过边界时不匹配。
- invalid measurement 直接 no_match。
- surrogate 即使误差为零也不得进入候选。
- 缺 height 时只比较 length/width 并记录 compared dimensions。

### 11.4 Backward compatibility

- 当前 MCB generator 核心测试保持通过。
- Matrix80 checker、selection、runner 和 reliability 测试保持通过。
- DatasetWriter、manifest、resume/quarantine 测试保持通过。
- required scene entity gate 与 Gazebo safety whitelist 测试保持通过。
- `git diff --check`、完整 `vision` 测试和 `colcon build` 通过后才可声称 Phase 1 完成。

## 12. Phase 2 与后续工作

后续单独设计和批准：

- 真正多目标同图 generator 和通用多类 DatasetWriter/audit。
- Contactor、Terminal、Relay 的完整 physical product Catalog 扩展。
- 真机 inference node 与 detection collection 输出接口。
- 多视角或点云融合 height measurement。
- 外观、OCR 和铭牌信息参与规格解析。
- 复杂灯光随机化和 Gazebo 自动恢复。
- 正式大规模多类别数据生成。
- 三个真实 CHINT Gazebo 模型的 Physical Workpiece Qualification：collision、惯量、接触、传送带稳定性和 UR5e 抓取验证。

## 13. 验收条件

Phase 1 只有在以下条件全部满足时才完成：

1. Catalog 严格区分 `simulation_surrogate` 与 `physical_product`。
2. 默认 resolver 永不返回 surrogate。
3. CHINT CAD raw bbox、semantic dimensions、axis mapping 和 provenance 同时保留。
4. 所有公开物理单位为 SI。
5. measurement 不用 OBB 像素宽高冒充物理尺寸，且数据不足时 fail closed。
6. height 未被伪造。
7. schema v2 现有字段与 Matrix80 行为保持不变。
8. Gazebo 数据集实体安全白名单未弱化。
9. 新功能和要求的 backward compatibility 回归测试全部通过。
10. 未生成新的正式 800 张数据，未修改已有 Matrix80 数据。
