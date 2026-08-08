# Robot3固定俯视RGB-D相机第一版实施计划

> **供智能代理执行：** 必须使用`superpowers:executing-plans`按任务执行；步骤使用复选框跟踪。用户禁止提交Git，因此所有提交步骤均省略。

**目标：** 在现有三机械臂Gazebo Classic生产场景中增加唯一、独立、固定、可复用的俯视RGB-D相机实体和启动链。

**架构：** `conveyor_belt_sim`提供静态SDF模型，单个Gazebo depth传感器通过标准`libgazebo_ros_camera.so`发布配准RGB-D；`production_line_bringup`提供独立spawn/TF launch，并由完整生产线只include一次。机器人描述、MoveIt和控制器保持不变。

**技术栈：** ROS 2 Humble launch、Gazebo Classic SDF 1.7、`gazebo_ros_camera`、`tf2_ros/static_transform_publisher`、Python unittest/XML解析。

## 全局约束

- 不修改任何机械臂Xacro、MoveIt模型、控制器、机器人坐标、装配桌或传送带位置。
- 不依赖或修复旧Realsense插件，只使用`libgazebo_ros_camera.so`。
- 不启动或控制机械臂，不发送MoveIt、轨迹或夹爪命令。
- 不修改现有MCB视觉消息格式或方向可信规则。
- 不创建重复相机实体或重复TF发布者。
- 不删除、回滚或覆盖任务前已有改动。
- 不执行`git commit`或`git push`。

---

### 任务1：SDF契约与视野测试

**文件：**
- 新建：`src/production_line_bringup/test/test_robot3_overhead_rgbd_camera.py`
- 新建：`src/conveyor_belt_sim/models/dg_robot3_overhead_rgbd_camera/model.config`
- 新建：`src/conveyor_belt_sim/models/dg_robot3_overhead_rgbd_camera/model.sdf`

**接口：**
- 模型名：`dg_robot3_overhead_rgbd_camera`
- link：`robot3_vision_camera_link`
- sensor：单个`type="depth"`
- plugin：`libgazebo_ros_camera.so`
- frame：`robot3_vision_camera_optical_frame`

- [ ] **步骤1：先编写失败测试**

测试直接解析将要交付的真实SDF，防止插件名错误、使用旧Realsense、RGB/Depth参数
不一致、话题映射错误或视野不足：

```python
def test_model_uses_one_standard_depth_camera(self):
    root = ET.parse(MODEL_SDF).getroot()
    sensors = root.findall('.//sensor')
    self.assertEqual(len(sensors), 1)
    self.assertEqual(sensors[0].get('type'), 'depth')
    plugin = sensors[0].find('plugin')
    self.assertEqual(plugin.get('filename'), 'libgazebo_ros_camera.so')
    self.assertNotIn('realsense', ET.tostring(root, encoding='unicode').lower())

def test_working_plane_coverage_meets_minimums(self):
    distance = 1.80 - 0.74
    hfov = 1.20
    vfov = 2.0 * math.atan(math.tan(hfov / 2.0) * 960.0 / 1280.0)
    self.assertGreaterEqual(2.0 * distance * math.tan(hfov / 2.0), 0.8)
    self.assertGreaterEqual(2.0 * distance * math.tan(vfov / 2.0), 0.9)
```

- [ ] **步骤2：运行红灯**

```bash
python3 src/production_line_bringup/test/test_robot3_overhead_rgbd_camera.py
```

预期：因`model.sdf`不存在而失败，测试文件本身无语法错误。

- [ ] **步骤3：创建模型**

SDF使用`<static>true</static>`，小型壳体visual，无复杂collision。传感器设置
1280×960、15 Hz、HFOV 1.20、clip 0.05到4.0；`camera_name=color`，
`frame_name=robot3_vision_camera_optical_frame`，remap为：

```text
color/depth/image_raw:=depth/image_raw
color/depth/camera_info:=depth/camera_info
```

- [ ] **步骤4：运行绿灯**

重复执行标准库测试，预期全部通过、退出码0。

---

### 任务2：独立相机launch与TF

**文件：**
- 新建：`src/production_line_bringup/launch/robot3_overhead_rgbd_camera.launch.py`
- 修改：`src/production_line_bringup/package.xml`

**接口：**
- 输入LaunchArgument：`camera_x/y/z`、`camera_roll/pitch/yaw`、`entity_name`、`camera_namespace`
- 输出TF：`world→robot3_vision_camera_link→robot3_vision_camera_optical_frame`
- 生成实体：恰好一个`spawn_entity.py`

- [ ] **步骤1：实现spawn**

解析`share/conveyor_belt_sim/models/dg_robot3_overhead_rgbd_camera/model.sdf`，使用
`-file`、八个可覆盖参数、`-robot_namespace`、`-reference_frame world`和120秒超时。

- [ ] **步骤2：实现唯一TF链**

world到camera_link使用与spawn相同位姿参数；camera_link到optical使用：

```text
translation: 0 0 0
roll=-1.5707963267948966 pitch=0 yaw=-1.5707963267948966
```

使用长选项`--x/--y/--z/--roll/--pitch/--yaw/--frame-id/--child-frame-id`，
避免参数顺序歧义。插件不发布TF。

- [ ] **步骤3：补充运行依赖并语法检查**

在`package.xml`增加`tf2_ros`执行依赖，然后运行独立launch的`py_compile`。

---

### 任务3：完整生产线唯一include

**文件：**
- 修改：`src/production_line_bringup/launch/split_three_ur5e_transfer_conveyor.launch.py`

**接口：**
- 消费：任务2独立launch的八个参数
- 产出：完整生产线中的唯一相机include

- [ ] **步骤1：声明并透传相机参数**

在主launch创建一次变量：

```python
# DG_ROBOT3_OVERHEAD_RGBD_CAMERA_20260804
robot3_overhead_rgbd_camera_launch = IncludeLaunchDescription(...)
```

主launch声明八个参数，默认位姿为`-1.1105,-0.6100,1.80,0,pi/2,-pi/2`，
默认实体名和namespace分别为`dg_robot3_overhead_rgbd_camera`与`/robot3_vision`。

- [ ] **步骤2：只返回一次include**

在`LaunchDescription`列表中只加入一次上述变量，不在主launch直接创建相机Node。

- [ ] **步骤3：执行唯一性检查**

用Python AST读取主launch：相机Include赋值恰好1、返回引用恰好1；搜索主launch中
`spawn_entity.py`与相机实体名组合应为0条直接spawn路径。

---

### 任务4：文档、静态检查、构建与运行验证

**文件：**
- 新建：`src/production_line_bringup/README.md`

**接口：**
- 记录默认值、话题、TF、光学约定、理论视野、ROI接口、YOLO烟雾测试和七阶段升级路线。

- [ ] **步骤1：写中文README**

明确`pickup_roi`和`assembly_roi`未来使用归一化`[u_min,v_min,u_max,v_max]`，本版
不写死像素；记录`/vision/coarse/target_pose`、`/vision/fine/pose_correction`仅预留。
明确当前best.pt是仅含`cube`的Detect模型，方向始终无效，不能声称MCB识别成功。

- [ ] **步骤2：执行静态验证**

运行两个launch的`py_compile`、标准库测试、查询`gz sdf --help`后使用真实支持的SDF
检查命令、`git diff --check`及唯一性脚本。

- [ ] **步骤3：执行构建验证**

执行用户指定的ROS source和两个包colcon build；检查安装后的model.sdf和launch。
缺少工具时记录原始错误，不安装依赖、不声称成功。

- [ ] **步骤4：条件式运行时验证**

只有实际ROS/Gazebo/GUI环境可用时才重新启动完整场景，检查唯一实体、四个话题、
频率、CameraInfo、TF、RGB/Depth画面和现有视觉节点订阅。没有cube时valid=false；
Detect模型orientation_valid=0.0。没有运行条件则逐项报告未验证。

- [ ] **步骤5：最终范围和Git检查**

确认受禁止的Xacro、MoveIt、机器人控制和视觉结果文件没有被本任务修改，执行完整
`git status --short`，按用户要求的23项顺序报告且不提交Git。
