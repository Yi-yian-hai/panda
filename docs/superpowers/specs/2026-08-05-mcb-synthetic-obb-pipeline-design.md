# MCB Gazebo 合成 OBB 数据链设计

日期：2026-08-05

## 目标与边界

本设计在现有 `mcb_vision_node` 与 `mcb_3d_grasp_node` 之前增加 Gazebo 合成数据、YOLO-OBB 标签、训练验证和真值评估能力。现有 Detect 权重继续输出 `orientation_valid=false`；只有 task 为 OBB 且类别包含 `mcb` 的权重才允许输出有效方向。系统只产生 `geometric_grasp_candidate`，不调用 MoveIt、机械臂、夹爪、attach 或 lock 服务。

数据集实体只允许使用 `dg_mcb_dataset_target` 和前缀 `dg_mcb_dataset_occluder_`。清理逻辑使用精确目标名或该前缀白名单，明确拒绝 `outfeed_photoeye`、`dg_mcb_outfeed_test` 和其他生产实体。生产模型、固定相机、机器人和世界文件保持不变。

## 模块边界

- `types.py`：不可变数据结构及有限数值验证。
- `model_geometry.py`：解析 MCB SDF 的碰撞盒、局部中心、尺寸、八角点和模型原点到底面偏移。
- `sampling.py`：确定性 split、Pose 和场景随机参数采样；根据旋转后最低角点计算放置高度。
- `projection.py`：刚体变换、针孔投影、凸包、最小面积 OBB、稳定角点排序和投影结果。
- `labels.py`：YOLO-OBB 九字段序列化、解析、合法性和角度/长短边标准化。
- `gazebo_client.py`：Gazebo 服务存在性、目标生成/设置/查询、灯光快照恢复及白名单清理。
- `capture.py`：RGB/Depth ApproximateTimeSynchronizer、新帧门限、CameraInfo/TF快照和原始 depth 保存。
- `randomization.py`：可复现灯光与遮挡参数；服务缺失时记录禁用原因。
- `dataset_writer.py`：原子样本写入、manifest、稳定 split、resume、不完整样本隔离和 rejection 记录。
- `generator_node.py`：ROS 参数、场景生命周期、重试、拒绝规则、真值发布和安全收尾编排。
- `audit_cli.py`、`preview_cli.py`：离线完整性审计和有限数量预览。
- `train_cli.py`、`validate_cli.py`：Ultralytics OBB 训练入口、权重守卫和自定义二维指标。
- `truth_evaluator_node.py`：将现有 V2 测量与同 sample_id 真值配对并写 CSV。

纯 Python 模块不导入 ROS、Gazebo 或 Ultralytics，普通单元测试可在无 ROS 环境运行。ROS/Ultralytics 依赖只在入口执行时延迟导入，并以明确错误退出。

## 坐标系与三维真值

`ModelGeometry.local_corners_8` 位于 SDF 模型局部坐标。`ScenePose` 的四元数把局部向量旋转到 `world`，再加模型参考原点位置。`world_to_camera` 明确定义为把 world 点变换到 ROS optical frame；optical frame 使用 X 向右、Y 向下、Z 向前。

针孔投影为：

```text
u = fx * X / Z + cx
v = fy * Y / Z + cy
```

所有相机后方或非有限点均拒绝。三维真值中心是局部包围盒中心经实体 6D Pose 变换后的 world 点；尺寸是 SDF 碰撞主盒 `0.036 × 0.070 × 0.082 m` 标准化后的 length、width、height；真值长轴、短轴和表面法向分别由局部 Y、X、Z 轴旋转到 world。该真值是模型包围盒和姿态真值，不是隐藏结构重建。

原生产 SDF 的主 collision 与主体 visual 均为 `<pose>0 0 0.041</pose>` 和 `<size>0.036 0.070 0.082</size>`，因此局部主盒中心为 `[0,0,0.041]`，底面在局部 `z=0`，`model_origin_to_bottom_m=0`。突出视觉件保存在外观中，但训练 OBB 以主 collision 三维盒定义为准。

## OBB 标签定义与排序

对有 roll/pitch 的物体，先投影三维包围盒八角点，计算二维凸包，再取凸包的最小面积旋转矩形。YOLO-OBB 每行严格为：

```text
class_id x1 y1 x2 y2 x3 y3 x4 y4
```

`class_id=0`。四角按图像坐标中的顺时针方向排列；起点取最小 `(y,x)` 字典序角点。若有方向翻转则反转除起点外的顺序，确保无自交并使相同几何不受 OpenCV返回顺序影响。坐标除以图像宽高归一化到 `[0,1]`。长边长度始终不小于短边，角度沿长边并归一化到 `[-pi/2, pi/2)`，按 180° 等价。

metadata 同时保存八角点投影、凸包、OBB 四角、实体 6D Pose、相机内外参和原始同步时间。二维 OBB 只代表投影包围矩形，不表示完整三维形状或 6D 姿态。

## 数据格式

数据根目录包含 `images/{train,val,test}`、`labels/...`、`depth/...`、`metadata/...`、`previews/`、`manifests/samples.jsonl`、`rejected/rejections.jsonl`、`data.yaml` 和 `dataset_summary.json`。同一样本四个核心文件使用 `mcb_NNNNNN` 基名。

metadata schema version 为 1，包含话题、RGB/Depth 时间戳与差值、depth encoding/dtype/scale、CameraInfo K/P/D、world-to-camera、实体 Pose、局部几何、world 真值轴、完整投影中间量、米制尺寸/距离、短边与长边真值可抓性、随机化和可见率。JSON 写入前递归拒绝 NaN/Inf。

manifest 每行记录 sample_id、split、seed、scene_group_id 和四类文件相对路径。样本先写临时文件并校验，再原子替换正式文件，最后追加 manifest；因此 manifest 是 resume 的提交点。不完整但未提交的文件移动到 `rejected/incomplete/`，不覆盖已提交样本。

## 随机化与可复现性

默认中心 `(-1.11053,-0.83199)`，XY 半范围 `(0.08,0.12)m`，yaw `[-180,180]°`，roll/pitch `[-12,12]°`，可配置扩大至 `±35°`。每个 scene group 从总 seed 和 group id 派生独立随机流；Pose、灯光、遮挡及 split 均只由该流决定。

旋转所有局部八角点得到相对模型原点的最低 world Z 分量 `z_min_rel`，再设置模型参考原点：

```text
origin_z = working_plane_z + plane_clearance_m - z_min_rel
```

所以最低顶点精确位于工作面上方 clearance，不硬编码模型 Z，也不会因 roll/pitch 穿入平面。

split 使用 `sha256(split_seed + scene_group_id)` 的稳定分位值。相同 scene group 的近重复帧永远进入同一集合，比例默认 70/20/10。

灯光仅在 `/gazebo/set_light_properties` 存在且类型匹配时随机化；基准参数在首个样本前保存，在正常退出、异常和 Ctrl+C 的 finally 路径恢复。服务缺失时继续无灯光随机化并记录 `disabled_reason`。遮挡物仅由数据集前缀实体构成，每样本清理；可见率用 MCB 表面采样点的目标深度与同步 Depth 比较，若深度证据不足则标为低质量估计而非伪造精确值。

## 同步、拒绝与失败处理

场景更新后记录 ROS 时间，只接受之后 RGB/Depth 时间戳，丢弃至少三组同步帧，并保存最后一组。同步使用 queue 10、slop 0.10 s；Depth `.npy` 保留原 dtype 和数值。

RGB/Depth/CameraInfo/TF超时、时间差过大、CameraInfo非法、角点在相机后方、OBB越界、面积不足、自交或退化、Depth不足、穿平面、可见率不足、JSON非有限、标签非九字段或归一化越界均拒绝。拒绝记录 seed、尝试、Pose、原因和时间戳，且不占正式 sample_id。

生成前验证目录可写、磁盘余量和 `num_samples<=200` 的无确认保护；更大请求明确拒绝。Ctrl+C 和异常只清理数据集实体、关闭 writer、恢复灯光，不停止 Gazebo 或生产场景。

## 与现有 V2 的关系

`mcb_vision_pipeline_v2.launch.py` 保留 `model_path`、`target_class_name`、`device` 接口。Detect 继续发布 theta=0 和 `orientation_valid=false`；OBB backend 使用真实四角和 theta。启动时对显式 OBB 目标进行 task/class 守卫，类别不含 `mcb` 时明确失败。

真值评估把二维 OBB角误差与三维 world yaw 误差分别计算。V2继续基于 RGB-D、TF、点云质量和米制尺寸判断抓取；metadata 的真值可抓性仅用于对比，绝不注入估计结果。真值节点与评估节点不发布任何机器人或夹爪控制消息。
