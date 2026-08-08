# MCB视觉识别第一版实施计划

> **供智能代理执行：** 必须使用 `superpowers:executing-plans`，按任务逐项实施并在每个检查点核对结果。步骤使用复选框跟踪。

**目标：** 在现有 ROS 2 Humble `vision` Python 包中加入可配置、可验证、兼容 Detect/Segment/OBB 的 MCB 二维视觉节点。

**架构：** 将 ROS 生命周期和消息发布、Ultralytics 模型适配、纯 Python 几何与稳定处理拆成三个模块。当前普通 Detect 权重只发布二维中心和水平框边长，方向始终无效；未来更换 OBB 权重时保持 ROS 接口不变。

**技术栈：** Python 3、ROS 2 Humble `rclpy`、`sensor_msgs`、`std_msgs`、`cv_bridge`、OpenCV、Ultralytics YOLO、pytest/unittest。

## 全局约束

- 只修改现有 `src/vision` 包及本功能的设计/计划文档，不创建第三个视觉包。
- 不修改机器人坐标、装配桌、传送带、MoveIt 配置或现有生产场景。
- 不控制机械臂，不发送运动命令，不执行抓取。
- 不实现或伪造深度、相机坐标、world 坐标、TF 或三维 Pose。
- 不安装、升级或删除系统依赖；只报告缺失项和建议命令。
- 不执行 `git commit`。
- 保留 `register_depth.launch.py` 和 `seg_and_det.launch.py` 原样。
- 当前 `best.pt` 是 Detect 模型，类别名为 `cube`；不得推测方向。

---

### 任务1：纯Python几何与稳定器

**文件：**
- 新建：`src/vision/test/test_mcb_geometry.py`
- 新建：`src/vision/vision/mcb_geometry.py`

**接口：**
- 产出：`normalize_axis_angle(angle_rad: float) -> float`
- 产出：`geometry_from_corners(corners) -> OrientedGeometry`
- 产出：`TargetMeasurement` 和 `MeasurementStabilizer(window_size: int)`
- 产出：`MeasurementStabilizer.add(measurement) -> TargetMeasurement`
- 产出：`MeasurementStabilizer.clear() -> None`

- [ ] **步骤1：编写会失败的几何测试**

测试使用 `unittest`，覆盖以下手算期望：

```python
def test_axis_angle_treats_zero_and_pi_as_equivalent(self):
    self.assertAlmostEqual(normalize_axis_angle(0.0), 0.0)
    self.assertAlmostEqual(normalize_axis_angle(math.pi), 0.0)

def test_rotated_rectangle_reports_long_and_short_sides(self):
    result = geometry_from_corners(((0, 0), (4, 0), (4, 2), (0, 2)))
    self.assertAlmostEqual(result.center_u, 2.0)
    self.assertAlmostEqual(result.center_v, 1.0)
    self.assertAlmostEqual(result.long_side, 4.0)
    self.assertAlmostEqual(result.short_side, 2.0)
    self.assertAlmostEqual(result.angle_rad, 0.0)

def test_ninety_degree_rotation_changes_long_axis(self):
    result = geometry_from_corners(((0, 0), (0, 4), (-2, 4), (-2, 0)))
    self.assertAlmostEqual(result.angle_rad, -math.pi / 2.0)

def test_stabilizer_handles_axis_angle_period_boundary(self):
    stable = MeasurementStabilizer(3)
    for degrees in (89.0, -89.0, 88.0):
        result = stable.add(make_measurement(math.radians(degrees)))
    self.assertLess(abs(abs(result.angle_rad) - math.pi / 2.0), math.radians(2.0))
```

- [ ] **步骤2：运行测试并确认因模块缺失而失败**

运行：

```bash
python3 src/vision/test/test_mcb_geometry.py
```

预期：非零退出，失败原因是 `vision.mcb_geometry` 尚不存在，而不是测试语法错误。

- [ ] **步骤3：实现最小几何模块**

实现不可变数据类和纯 Python 计算：

```python
@dataclass(frozen=True)
class OrientedGeometry:
    center_u: float
    center_v: float
    long_side: float
    short_side: float
    angle_rad: float

def normalize_axis_angle(angle_rad):
    return (float(angle_rad) + math.pi / 2.0) % math.pi - math.pi / 2.0
```

四角点中心取均值，邻边用 `math.hypot`，长边向量用 `atan2`。稳定器使用有限长度 `deque`，数值字段取 `statistics.median`；有效 OBB 角度对 `2*angle` 求圆均值再除以二。

- [ ] **步骤4：运行测试并确认通过**

运行：

```bash
PYTHONPATH=src/vision python3 src/vision/test/test_mcb_geometry.py
```

预期：全部测试通过、退出码为0。

---

### 任务2：统一检测后端和确定性目标选择

**文件：**
- 修改：`src/vision/test/test_mcb_geometry.py`
- 新建：`src/vision/vision/mcb_detection_backend.py`

**接口：**
- 消费：`geometry_from_corners`
- 产出：`DetectionCandidate`
- 产出：`select_best_detection(detections, target_class_name, confidence_threshold)`
- 产出：`UltralyticsDetectionBackend(model_path: str, device: str)`
- 产出：`UltralyticsDetectionBackend.detect(image) -> list[DetectionCandidate]`

- [ ] **步骤1：先添加目标选择失败测试**

```python
def test_selection_filters_class_and_threshold_then_uses_highest_confidence(self):
    detections = [
        candidate('other', 0.99),
        candidate('cube', 0.49),
        candidate('cube', 0.80),
        candidate('cube', 0.90),
    ]
    result = select_best_detection(detections, 'cube', 0.50)
    self.assertEqual(result.confidence, 0.90)

def test_selection_returns_none_without_current_match(self):
    self.assertIsNone(select_best_detection([candidate('other', 0.99)], 'cube', 0.50))
```

- [ ] **步骤2：运行并确认因后端模块缺失而失败**

运行：

```bash
PYTHONPATH=src/vision python3 src/vision/test/test_mcb_geometry.py
```

预期：非零退出，失败原因是 `vision.mcb_detection_backend` 尚不存在。

- [ ] **步骤3：实现后端**

`DetectionCandidate` 固定包含：

```python
class_name, confidence, center_u, center_v,
long_side, short_side, angle_rad, orientation_valid,
bbox_xyxy, corners
```

Ultralytics 在构造后端时延迟导入并加载：

```python
from ultralytics import YOLO
self._model = YOLO(model_path)
self.task = str(self._model.task)
self.names = dict(self._model.names)
```

只允许 `detect`、`segment` 和 `obb`。Detect/Segment 从 `result.boxes.xyxy/conf/cls` 转换，角度固定为0且方向无效；OBB 从 `result.obb.xyxyxyxy/conf/cls` 转换并调用四角点几何函数。推理只传 `source=image`、`conf=confidence_threshold`、`device=device` 和 `verbose=False`。

- [ ] **步骤4：运行测试并确认通过**

运行：

```bash
PYTHONPATH=src/vision python3 src/vision/test/test_mcb_geometry.py
```

预期：几何、稳定器和目标选择测试全部通过。

---

### 任务3：ROS节点、调试图像与未来接口边界

**文件：**
- 新建：`src/vision/vision/mcb_vision_node.py`

**接口：**
- 消费：`UltralyticsDetectionBackend`、`select_best_detection`、`MeasurementStabilizer`
- 订阅：参数 `image_topic` 指定的 `sensor_msgs/msg/Image`
- 发布：`std_msgs/msg/Bool`、`std_msgs/msg/Float32MultiArray`、可选的 `sensor_msgs/msg/Image`
- 产出：`main(args=None)` console-script入口

- [ ] **步骤1：实现参数声明和严格校验**

声明十个必需参数。空 `model_path` 使用：

```python
Path(get_package_share_directory('vision')) / 'models' / 'best.pt'
```

空 `image_topic`、不存在的模型、阈值越界或窗口小于1时抛出带参数名的 `RuntimeError`。初始化中不创建深度订阅、TF、MoveIt或任何运动客户端。

- [ ] **步骤2：实现逐帧数据流**

回调严格执行：Image转BGR → 后端推理 → 类别/阈值筛选 → 最高置信度目标 → 稳定器 → 发布。无匹配结果或异常时：

```python
self._stabilizer.clear()
self._valid_publisher.publish(Bool(data=False))
```

无效帧不发布新的 `target_2d`。有效帧发布固定七字段数组：

```python
[center_u, center_v, long_side, short_side,
 angle_rad, confidence, 1.0 if orientation_valid else 0.0]
```

- [ ] **步骤3：实现调试绘图**

Detect/Segment画水平框，OBB画四边形；两者都画中心、长短轴，并显示类别、置信度、角度和方向状态。非OBB必须写出 `NO ORIENTATION`。发布图像复制原始消息头。

- [ ] **步骤4：执行节点静态语法检查**

运行：

```bash
python3 -m py_compile \
  src/vision/vision/mcb_vision_node.py \
  src/vision/vision/mcb_detection_backend.py \
  src/vision/vision/mcb_geometry.py
```

预期：退出码为0；此检查不等同于ROS运行验证。

---

### 任务4：配置、Launch和包安装规则

**文件：**
- 新建：`src/vision/config/mcb_vision_v1.yaml`
- 新建：`src/vision/launch/mcb_vision_v1.launch.py`
- 修改：`src/vision/setup.py:1-36`
- 修改：`src/vision/package.xml:6-19`

**接口：**
- 产出：`mcb_vision = vision.mcb_vision_node:main`
- 产出：全部十个参数的LaunchArgument覆盖
- 产出：安装后的 `share/vision/config`、`share/vision/launch` 和 `share/vision/models/best.pt`

- [ ] **步骤1：创建YAML配置**

默认值为：模型路径空、图像话题空、类别 `cube`、阈值0.50、设备 `cpu`、三个规定输出话题、窗口1、发布调试图为真。

- [ ] **步骤2：创建Launch文件**

为十个参数逐一声明 `DeclareLaunchArgument`，布尔和整数参数用 `ParameterValue` 指定类型，并通过 `Node(parameters=[config_file, overrides])` 启动 `mcb_vision`。

- [ ] **步骤3：更新setup.py**

使用 `find_packages(exclude=('test',))` 安装 Python 包；data_files 只收集 `launch/*launch.py`、`config/*.yaml`、`rviz/*.rviz`，并把唯一权重明确映射到 `share/vision/models`。加入console script，不安装测试、缓存或备份。

- [ ] **步骤4：更新package.xml**

保留原有依赖，补充 `sensor_msgs`、`cv_bridge`、`ament_index_python` 和 `python3-opencv`。不伪造不存在的ROS版Ultralytics依赖；README单独报告Python依赖。

- [ ] **步骤5：执行四文件py_compile**

运行用户指定的完整命令并记录退出码。

---

### 任务5：README接口说明和全量验证

**文件：**
- 修改：`src/vision/README.md`

**接口：**
- 记录七字段数组语义、Detect方向限制、运行命令、依赖建议和未来深度/TF接入点。

- [ ] **步骤1：补充中文README章节**

写清当前权重为Detect且类别是 `cube`，给出launch覆盖示例和三个输出话题。明确未来保留：`depth_topic`、`camera_info_topic`、`camera_frame`、`world_frame`、`/vision/mcb/target_pose`、三种抓取姿态及yaw公式；声明本版不发布这些数据。

- [ ] **步骤2：执行单元测试**

依次运行：

```bash
PYTHONPATH=src/vision python3 src/vision/test/test_mcb_geometry.py
pytest -q src/vision/test/test_mcb_geometry.py
```

若pytest缺失，记录原始错误并仅建议安装，不执行安装。

- [ ] **步骤3：执行ROS构建与包检查**

依次执行用户指定的 `source /opt/ros/humble/setup.bash`、`colcon build --symlink-install --packages-select vision --event-handlers console_direct+`、`source install/setup.bash` 和 `ros2 pkg prefix vision`。任一工具缺失时记录具体条件，不将后续步骤标为成功。

- [ ] **步骤4：条件式运行时验证**

只有存在ROS 2、可导入依赖、真实RGB图像话题和相机数据时，才启动节点并检查valid、target_2d和annotated_image频率。否则明确写“未完成运行时检测”及缺失条件。

- [ ] **步骤5：最终质量检查**

运行：

```bash
git diff --check
git status --short
git diff -- src/vision
```

逐项复核验收要求，确认没有机器人/MoveIt/生产场景文件进入本次diff，并按用户规定的13项格式报告。
